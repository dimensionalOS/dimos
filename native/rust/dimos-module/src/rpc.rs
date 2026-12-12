// Copyright 2026 Dimensional Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! RPCs a native module serves, on the same wire as python's `LCMRPC` and `ZenohRPC`.

use std::fmt::Display;
use std::future::Future;
use std::io;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

use ciborium::Value;
use serde::de::DeserializeOwned;
use serde::Serialize;
use tokio::sync::{mpsc, oneshot, Notify};
use tracing::{debug, error};

use crate::transport::Transport;

/// `RPC_WIRE_VERSION` in `dimos/protocol/rpc/pubsubrpc.py`.
const RPC_WIRE_VERSION: u64 = 1;
/// `TAG_TUPLE` in `dimos/protocol/encode/cbor.py`, which wraps every python tuple.
const TAG_TUPLE: u64 = 4040;

/// What a handler answers: the CBOR-encoded result, or the error python raises.
pub type RpcReply = Result<Vec<u8>, RpcError>;

/// An error the caller raises as the python builtin `type_name`.
#[derive(Debug, Clone, PartialEq)]
pub struct RpcError {
    type_name: &'static str,
    message: String,
}

impl RpcError {
    /// Raised on the caller as `RuntimeError(message)`.
    pub fn new(message: impl Into<String>) -> Self {
        Self {
            type_name: "RuntimeError",
            message: message.into(),
        }
    }

    /// Raised on the caller as `TypeError(message)`, like a python call with bad arguments.
    pub fn type_error(message: impl Into<String>) -> Self {
        Self {
            type_name: "TypeError",
            message: message.into(),
        }
    }

    /// Encode a handler's return value, used by `#[rpc_methods]`.
    pub fn reply<T: Serialize, E: Display>(result: Result<T, E>) -> RpcReply {
        let value = result.map_err(|e| RpcError::new(e.to_string()))?;
        let mut out = Vec::new();
        ciborium::into_writer(&value, &mut out)
            .map_err(|e| RpcError::new(format!("failed to encode the rpc result: {e}")))?;
        Ok(out)
    }

    /// The `serialize_exception` dict python's `deserialize_exception` rebuilds.
    pub(crate) fn encode(&self) -> Vec<u8> {
        let exception = Value::Map(vec![
            (text("type_name"), text(self.type_name)),
            (text("type_module"), text("builtins")),
            (text("args"), Value::Array(vec![text(&self.message)])),
            (
                text("traceback"),
                text(&format!(
                    "{}: {} (raised in a native module)",
                    self.type_name, self.message
                )),
            ),
        ]);
        to_cbor(&exception)
    }
}

impl Display for RpcError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {}", self.type_name, self.message)
    }
}

/// The methods of a `#[rpc_methods]` impl block. Implemented only by that macro.
pub trait RpcMethods {
    const NAMES: &'static [&'static str];

    fn call_rpc(&mut self, method: &str, body: Vec<u8>) -> impl Future<Output = RpcReply> + Send;

    /// The block's `start` method, which python's `start()` runs.
    fn start(&mut self) -> impl Future<Output = Result<(), String>> + Send {
        async { Ok(()) }
    }

    /// The block's `stop` method, which python's `stop()` runs.
    fn stop(&mut self) -> impl Future<Output = Result<(), String>> + Send {
        async { Ok(()) }
    }
}

/// One incoming call, answered by the module's own loop.
pub struct RpcCall {
    method: String,
    body: Vec<u8>,
    // None for a call_nowait: nobody waits for the answer.
    reply: Option<oneshot::Sender<RpcReply>>,
}

impl Drop for RpcCall {
    fn drop(&mut self) {
        if let Some(tx) = self.reply.take() {
            let _ = tx.send(Err(RpcError::new(format!(
                "{} interrupted: the module has stopped",
                self.method
            ))));
        }
    }
}

impl RpcCall {
    /// Send `reply` to the caller, when one waits for it.
    pub(crate) fn respond(mut self, reply: RpcReply) {
        if let Err(e) = &reply {
            error!(method = %self.method, error = %e, "rpc failed");
        }
        if let Some(tx) = self.reply.take() {
            if tx.send(reply).is_err() {
                debug!(method = %self.method, "the caller stopped waiting before the reply");
            }
        }
    }

    /// Run the call on `module` and send the answer back to the caller.
    pub async fn answer<M: RpcMethods>(mut self, module: &mut M) {
        let reply = module
            .call_rpc(&self.method, std::mem::take(&mut self.body))
            .await;
        self.respond(reply);
    }
}

/// The `#[rpc]` field: where the transport queues calls for the module's loop.
pub struct RpcInbox {
    receiver: mpsc::UnboundedReceiver<RpcCall>,
}

impl RpcInbox {
    /// Unbounded, like the queue of Python's rpc thread pool: a busy module delays calls, never refuses them.
    pub(crate) fn new() -> (mpsc::UnboundedSender<RpcCall>, Self) {
        let (tx, receiver) = mpsc::unbounded_channel();
        (tx, Self { receiver })
    }

    pub async fn recv(&mut self) -> Option<RpcCall> {
        self.receiver.recv().await
    }
}

/// The positional and keyword arguments of one call, bound to parameters by `#[rpc_methods]`.
pub struct RpcArgs {
    positional: Vec<Option<Value>>,
    keyword: Vec<(String, Value)>,
}

impl RpcArgs {
    pub fn decode(body: &[u8]) -> Result<Self, RpcError> {
        let bad =
            |why: &str| RpcError::type_error(format!("rpc body is not (args, kwargs): {why}"));
        let value: Value = ciborium::from_reader(body).map_err(|e| bad(&e.to_string()))?;
        let Value::Array(parts) = untag(value)? else {
            return Err(bad("not a pair"));
        };
        let [args, kwargs]: [Value; 2] = parts.try_into().map_err(|_| bad("not a pair"))?;
        let Value::Array(args) = args else {
            return Err(bad("args is not a tuple"));
        };
        let Value::Map(kwargs) = kwargs else {
            return Err(bad("kwargs is not a dict"));
        };
        let keyword = kwargs
            .into_iter()
            .map(|(key, value)| match key {
                Value::Text(key) => Ok((key, value)),
                _ => Err(bad("a kwargs key is not a str")),
            })
            .collect::<Result<_, _>>()?;
        Ok(Self {
            positional: args.into_iter().map(Some).collect(),
            keyword,
        })
    }

    /// Parameter `index`, passed positionally or by `name`.
    pub fn take<T: DeserializeOwned>(&mut self, index: usize, name: &str) -> Result<T, RpcError> {
        let by_name = self.keyword.iter().position(|(key, _)| key == name);
        let value = match (self.positional.get_mut(index), by_name) {
            (Some(_), Some(_)) => {
                return Err(RpcError::type_error(format!(
                    "got multiple values for argument '{name}'"
                )))
            }
            (Some(slot), None) => slot.take().expect("each parameter is taken once"),
            (None, Some(at)) => self.keyword.remove(at).1,
            (None, None) => {
                return Err(RpcError::type_error(format!(
                    "missing required argument '{name}'"
                )))
            }
        };
        let as_float = match &value {
            Value::Integer(i) => Some(Value::Float(i128::from(*i) as f64)),
            _ => None,
        };
        value
            .deserialized()
            // python passes 2 where a float is meant, as python's own float params allow.
            .or_else(|e| as_float.ok_or(e)?.deserialized())
            .map_err(|e| RpcError::type_error(format!("argument '{name}': {e}")))
    }

    /// Refuse arguments no parameter took.
    pub fn finish(self, parameters: usize) -> Result<(), RpcError> {
        if self.positional.len() > parameters {
            return Err(RpcError::type_error(format!(
                "takes {parameters} positional arguments but {} were given",
                self.positional.len()
            )));
        }
        if let Some((key, _)) = self.keyword.first() {
            return Err(RpcError::type_error(format!(
                "got an unexpected keyword argument '{key}'"
            )));
        }
        Ok(())
    }
}

/// Unwrap python's tuple tags. Any other tag is a python type rust cannot rebuild.
fn untag(value: Value) -> Result<Value, RpcError> {
    Ok(match value {
        Value::Tag(TAG_TUPLE, inner) => untag(*inner)?,
        Value::Tag(tag, _) => {
            return Err(RpcError::type_error(format!(
                "argument holds a python-only type (CBOR tag {tag})"
            )))
        }
        Value::Array(items) => {
            Value::Array(items.into_iter().map(untag).collect::<Result<_, _>>()?)
        }
        Value::Map(entries) => Value::Map(
            entries
                .into_iter()
                .map(|(k, v)| Ok((untag(k)?, untag(v)?)))
                .collect::<Result<_, RpcError>>()?,
        ),
        other => other,
    })
}

/// Where python serves one rpc (`call_address` in dimos/protocol/rpc), sent on the launch line.
#[derive(Debug, Clone, PartialEq, serde::Deserialize)]
pub struct RpcAddress {
    /// The full rpc name, which pubsub requests carry.
    pub name: String,
    #[serde(flatten)]
    pub wire: RpcWire,
}

/// The transport-specific part of an [`RpcAddress`].
#[derive(Debug, Clone, PartialEq, serde::Deserialize)]
#[serde(untagged)]
pub enum RpcWire {
    /// Requests on one topic, replies on another.
    PubSub { request: String, response: String },
    /// One key that answers queries, and the encoding that marks a reply as an error.
    Query { key: String, error_encoding: String },
}

/// The launch line's `rpc` section: where to serve each rpc, and the module's start and stop.
#[derive(Debug, PartialEq)]
pub(crate) struct RpcWiring {
    pub(crate) calls: std::collections::HashMap<String, RpcAddress>,
    /// The module's own start and stop rpcs, which run its hooks.
    pub(crate) lifecycle: (RpcAddress, RpcAddress),
    /// Where and as what the module registers once its rpcs are served.
    pub(crate) register: Register,
}

/// The shared channel every registration goes on, and the kind and name this module registers as.
#[derive(Debug, PartialEq, serde::Deserialize)]
pub(crate) struct Register {
    pub(crate) channel: String,
    /// What the registration says it is, which the wrapper matches on.
    pub(crate) kind: String,
    pub(crate) name: String,
}

/// What the module tells the wrapper once its rpcs are served: its kind, its name, and its rpcs.
pub(crate) fn registration(register: &Register, rpcs: &[&str]) -> Vec<u8> {
    #[derive(Serialize)]
    struct Registration<'a> {
        kind: &'a str,
        name: &'a str,
        rpcs: &'a [&'a str],
    }
    let mut out = Vec::new();
    ciborium::into_writer(
        &Registration {
            kind: &register.kind,
            name: &register.name,
            rpcs,
        },
        &mut out,
    )
    .expect("a registration always encodes");
    out
}

/// The launch line's `rpc` section. None when unused.
pub(crate) fn rpc_wiring_from_launch(
    launch: &serde_json::Value,
    methods: &[&str],
) -> io::Result<Option<RpcWiring>> {
    #[derive(serde::Deserialize)]
    struct Section {
        #[serde(default)]
        calls: std::collections::HashMap<String, RpcAddress>,
        start: Option<RpcAddress>,
        stop: Option<RpcAddress>,
        register: Option<Register>,
    }
    let invalid = |msg: String| io::Error::new(io::ErrorKind::InvalidData, msg);
    let Some(rpc) = launch.get("rpc").filter(|v| !v.is_null()) else {
        if !methods.is_empty() {
            return Err(invalid(format!(
                "the module serves #[rpc_methods] {methods:?}, but its launch line has no rpc section"
            )));
        }
        return Ok(None);
    };
    let section: Section = serde_json::from_value(rpc.clone())
        .map_err(|e| invalid(format!("the launch line's rpc section is malformed: {e}")))?;
    let lifecycle = match (section.start, section.stop) {
        (Some(start), Some(stop)) => (start, stop),
        (None, None) if methods.is_empty() => return Ok(None),
        _ => {
            return Err(invalid(
                "the launch line's rpc section needs both start and stop".into(),
            ))
        }
    };
    let register = section
        .register
        .ok_or_else(|| invalid("the launch line's rpc section has no register channel".into()))?;
    Ok(Some(RpcWiring {
        calls: section.calls,
        lifecycle,
        register,
    }))
}

fn text(s: &str) -> Value {
    Value::Text(s.to_string())
}

fn to_cbor(value: &Value) -> Vec<u8> {
    let mut out = Vec::new();
    ciborium::into_writer(value, &mut out).expect("a ciborium Value always encodes");
    out
}

fn map_get<'a>(map: &'a [(Value, Value)], key: &str) -> Option<&'a Value> {
    map.iter()
        .find(|(k, _)| matches!(k, Value::Text(t) if t == key))
        .map(|(_, v)| v)
}

/// A pubsub request (`RPCReq`): its id, None for call_nowait, and its body.
fn parse_request(data: &[u8], name: &str) -> Option<(Option<f64>, Vec<u8>)> {
    let Ok(Value::Map(req)) = ciborium::from_reader::<Value, _>(data) else {
        error!(rpc = name, "dropping an rpc request that is not a CBOR map");
        return None;
    };
    let version = map_get(&req, "v")
        .and_then(|v| v.as_integer())
        .map(u64::try_from);
    if !matches!(version, Some(Ok(RPC_WIRE_VERSION))) {
        error!(
            rpc = name,
            "ignoring an rpc request from another wire version"
        );
        return None;
    }
    if !matches!(map_get(&req, "name"), Some(Value::Text(n)) if n == name) {
        return None;
    }
    let body = map_get(&req, "args")?.as_bytes()?.clone();
    let id = map_get(&req, "id").and_then(|id| id.as_float());
    Some((id, body))
}

/// A pubsub response (`RPCRes`).
fn encode_response(id: f64, reply: &RpcReply) -> Vec<u8> {
    let (key, payload) = match reply {
        Ok(result) => ("res", result.clone()),
        Err(e) => ("exception", e.encode()),
    };
    to_cbor(&Value::Map(vec![
        (text("v"), Value::Integer(RPC_WIRE_VERSION.into())),
        (text("id"), Value::Float(id)),
        (text(key), Value::Bytes(payload)),
    ]))
}

static PENDING_REPLIES: AtomicUsize = AtomicUsize::new(0);
static REPLIES_SENT: Notify = Notify::const_new();

/// A reply the transport still owes a caller; the module waits for these before it exits.
pub(crate) struct PendingReply(());

impl PendingReply {
    pub(crate) fn new() -> Self {
        PENDING_REPLIES.fetch_add(1, Ordering::SeqCst);
        Self(())
    }
}

impl Drop for PendingReply {
    fn drop(&mut self) {
        if PENDING_REPLIES.fetch_sub(1, Ordering::SeqCst) == 1 {
            REPLIES_SENT.notify_waiters();
        }
    }
}

/// Wait until every owed reply is sent.
pub(crate) async fn replies_sent() {
    loop {
        let sent = REPLIES_SENT.notified();
        tokio::pin!(sent);
        sent.as_mut().enable();
        if PENDING_REPLIES.load(Ordering::SeqCst) == 0 {
            return;
        }
        sent.await;
    }
}

/// Queue a call without waiting; Some(answer) when the caller waits.
pub(crate) fn admit(
    inbox: &mpsc::UnboundedSender<RpcCall>,
    method: String,
    body: Vec<u8>,
    wants_reply: bool,
) -> Result<Option<oneshot::Receiver<RpcReply>>, RpcError> {
    let (tx, rx) = if wants_reply {
        let (tx, rx) = oneshot::channel();
        (Some(tx), Some(rx))
    } else {
        (None, None)
    };
    let call = RpcCall {
        method,
        body,
        reply: tx,
    };
    match inbox.send(call) {
        Ok(()) => Ok(rx),
        Err(mpsc::error::SendError(call)) => Err(RpcError::new(format!(
            "{} refused: the module has stopped",
            call.method
        ))),
    }
}

/// `PubSubRPCMixin.serve_rpc` over a plain pubsub transport.
pub(crate) async fn serve_over_pubsub<T: Transport>(
    transport: Arc<T>,
    address: RpcAddress,
    method: String,
    inbox: mpsc::UnboundedSender<RpcCall>,
) -> io::Result<()> {
    let RpcWire::PubSub {
        request: request_topic,
        response: response_topic,
    } = address.wire
    else {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!(
                "rpc {} has no request and response topics to serve on",
                address.name
            ),
        ));
    };
    let name = address.name;
    let runtime = tokio::runtime::Handle::current();
    let publisher = Arc::clone(&transport);
    let on_request = move |data: &[u8]| {
        let Some((id, body)) = parse_request(data, &name) else {
            return;
        };
        // Track the reply before the module can receive the call and shut down.
        let pending = id.map(|_| PendingReply::new());
        let admitted = admit(&inbox, method.clone(), body, id.is_some());
        let Some(id) = id else {
            if let Err(e) = admitted {
                error!(error = %e, "dropped a call_nowait");
            }
            return;
        };
        let (publisher, topic) = (Arc::clone(&publisher), response_topic.clone());
        runtime.spawn(async move {
            let _pending = pending;
            let reply = match admitted {
                Ok(answer) => match answer.expect("a call with an id waits").await {
                    Ok(reply) => reply,
                    Err(_) => return,
                },
                Err(refused) => Err(refused),
            };
            if let Err(e) = publisher.publish(&topic, encode_response(id, &reply)).await {
                error!(topic = %topic, error = %e, "failed to publish an rpc reply");
            }
        });
    };
    transport
        .subscribe(&request_topic, Arc::new(on_request))
        .await
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cbor(value: Value) -> Vec<u8> {
        to_cbor(&value)
    }

    fn tuple(items: Vec<Value>) -> Value {
        Value::Tag(TAG_TUPLE, Box::new(Value::Array(items)))
    }

    /// python: encode(((args...), {kwargs...}))
    fn body(args: Vec<Value>, kwargs: Vec<(&str, Value)>) -> Vec<u8> {
        cbor(tuple(vec![
            tuple(args),
            Value::Map(kwargs.into_iter().map(|(k, v)| (text(k), v)).collect()),
        ]))
    }

    #[test]
    fn binds_positional_then_keyword_arguments() {
        let mut args =
            RpcArgs::decode(&body(vec![Value::Float(1.5)], vec![("label", text("x"))])).unwrap();
        assert_eq!(args.take::<f64>(0, "gain").unwrap(), 1.5);
        assert_eq!(args.take::<String>(1, "label").unwrap(), "x");
        args.finish(2).unwrap();
    }

    #[test]
    fn a_python_int_fills_a_float_parameter() {
        let mut args = RpcArgs::decode(&body(vec![Value::Integer(2.into())], vec![])).unwrap();
        assert_eq!(args.take::<f64>(0, "gain").unwrap(), 2.0);
    }

    #[test]
    fn a_tuple_argument_arrives_as_a_list() {
        let mut args = RpcArgs::decode(&body(
            vec![tuple(vec![
                Value::Integer(1.into()),
                Value::Integer(2.into()),
            ])],
            vec![],
        ))
        .unwrap();
        assert_eq!(args.take::<Vec<i64>>(0, "pair").unwrap(), vec![1, 2]);
    }

    #[test]
    fn missing_extra_and_duplicate_arguments_are_type_errors() {
        let mut args = RpcArgs::decode(&body(vec![], vec![])).unwrap();
        assert_eq!(
            args.take::<f64>(0, "gain").unwrap_err().type_name,
            "TypeError"
        );

        let args = RpcArgs::decode(&body(vec![Value::Null], vec![])).unwrap();
        assert!(args.finish(0).unwrap_err().message.contains("positional"));

        let args = RpcArgs::decode(&body(vec![], vec![("nope", Value::Null)])).unwrap();
        assert!(args.finish(0).unwrap_err().message.contains("'nope'"));

        let mut args = RpcArgs::decode(&body(
            vec![Value::Float(1.0)],
            vec![("gain", Value::Float(2.0))],
        ))
        .unwrap();
        assert!(args
            .take::<f64>(0, "gain")
            .unwrap_err()
            .message
            .contains("multiple"));
    }

    #[test]
    fn a_python_only_type_is_refused() {
        let numpy = Value::Tag(4044, Box::new(Value::Null));
        assert!(RpcArgs::decode(&body(vec![numpy], vec![])).is_err());
    }

    #[test]
    fn a_wrong_argument_type_names_the_argument() {
        let mut args = RpcArgs::decode(&body(vec![text("fast")], vec![])).unwrap();
        assert!(args
            .take::<f64>(0, "gain")
            .unwrap_err()
            .message
            .contains("'gain'"));
    }

    #[test]
    fn a_handler_error_becomes_a_runtime_error() {
        let err = RpcError::reply::<(), _>(Err("boom")).unwrap_err();
        assert_eq!(err, RpcError::new("boom"));
        let Value::Map(exception) = ciborium::from_reader(&err.encode()[..]).unwrap() else {
            panic!("exception is a map");
        };
        assert_eq!(
            map_get(&exception, "type_name"),
            Some(&text("RuntimeError"))
        );
        assert_eq!(map_get(&exception, "type_module"), Some(&text("builtins")));
        assert_eq!(
            map_get(&exception, "args"),
            Some(&Value::Array(vec![text("boom")]))
        );
    }

    #[test]
    fn parses_a_python_request_and_answers_with_its_id() {
        let req = cbor(Value::Map(vec![
            (text("v"), Value::Integer(1.into())),
            (text("name"), text("gain/set_gain")),
            (text("args"), Value::Bytes(b"body".to_vec())),
            (text("id"), Value::Float(12.5)),
        ]));
        assert_eq!(
            parse_request(&req, "gain/set_gain"),
            Some((Some(12.5), b"body".to_vec()))
        );
        assert_eq!(parse_request(&req, "gain/other"), None);

        let Value::Map(res) =
            ciborium::from_reader(&encode_response(12.5, &Ok(vec![1]))[..]).unwrap()
        else {
            panic!("response is a map");
        };
        assert_eq!(map_get(&res, "id"), Some(&Value::Float(12.5)));
        assert_eq!(map_get(&res, "res"), Some(&Value::Bytes(vec![1])));
    }

    #[test]
    fn another_wire_version_is_ignored() {
        let req = cbor(Value::Map(vec![
            (text("v"), Value::Integer(2.into())),
            (text("name"), text("gain/set_gain")),
            (text("args"), Value::Bytes(vec![])),
            (text("id"), Value::Null),
        ]));
        assert_eq!(parse_request(&req, "gain/set_gain"), None);
    }

    fn address(name: &str) -> serde_json::Value {
        serde_json::json!({"name": name, "request": format!("/rpc/{name}/req"), "response": format!("/rpc/{name}/res")})
    }

    #[test]
    fn served_rpcs_need_an_rpc_section_and_a_register_channel() {
        let mut launch = serde_json::json!({"rpc": {
            "calls": {"set_gain": address("gain/set_gain")},
            "start": address("gain/start"),
            "stop": address("gain/stop"),
            "register": {"channel": "core/register", "kind": "module", "name": "gain"},
        }});
        let wiring = rpc_wiring_from_launch(&launch, &["set_gain"])
            .unwrap()
            .unwrap();
        assert_eq!(
            wiring.calls["set_gain"].wire,
            RpcWire::PubSub {
                request: "/rpc/gain/set_gain/req".into(),
                response: "/rpc/gain/set_gain/res".into(),
            }
        );
        assert_eq!(wiring.lifecycle.0.name, "gain/start");
        assert_eq!(wiring.register.channel, "core/register");
        assert_eq!(wiring.register.name, "gain");
        assert!(rpc_wiring_from_launch(&serde_json::json!({}), &["set_gain"]).is_err());
        assert_eq!(
            rpc_wiring_from_launch(&serde_json::json!({}), &[]).unwrap(),
            None
        );
        launch["rpc"].as_object_mut().unwrap().remove("register");
        assert!(rpc_wiring_from_launch(&launch, &["set_gain"]).is_err());
    }

    #[test]
    fn served_rpcs_need_both_start_and_stop() {
        let zenoh = |name: &str| serde_json::json!({"name": name, "key": format!("dimos/rpc/{name}"), "error_encoding": "dimos/rpc-exception"});
        let launch = serde_json::json!({"rpc": {"start": zenoh("gain/start"), "stop": zenoh("gain/stop"), "register": {"channel": "r", "kind": "module", "name": "gain"}}});
        let (start, _) = rpc_wiring_from_launch(&launch, &[])
            .unwrap()
            .unwrap()
            .lifecycle;
        assert_eq!(
            start.wire,
            RpcWire::Query {
                key: "dimos/rpc/gain/start".into(),
                error_encoding: "dimos/rpc-exception".into()
            }
        );
        let half = serde_json::json!({"rpc": {"start": zenoh("gain/start"), "register": {"channel": "r", "kind": "module", "name": "gain"}}});
        assert!(rpc_wiring_from_launch(&half, &[]).is_err());
        let no_lifecycle = serde_json::json!({"rpc": {
            "calls": {"set_gain": address("gain/set_gain")},
            "register": {"channel": "r", "kind": "module", "name": "gain"},
        }});
        assert!(rpc_wiring_from_launch(&no_lifecycle, &["set_gain"]).is_err());
    }

    #[test]
    fn the_registration_names_a_module_and_lists_its_rpcs() {
        let decoded: Value = ciborium::from_reader(
            &registration(
                &Register {
                    channel: "r".into(),
                    kind: "module".into(),
                    name: "gain".into(),
                },
                &["set_gain"],
            )[..],
        )
        .unwrap();
        assert_eq!(
            decoded,
            Value::Map(vec![
                (text("kind"), text("module")),
                (text("name"), text("gain")),
                (text("rpcs"), Value::Array(vec![text("set_gain")])),
            ])
        );
    }

    #[test]
    fn a_stopped_module_refuses_calls() {
        let (inbox, mut receiver) = RpcInbox::new();
        let mut active = admit(&inbox, "add".into(), vec![], true).unwrap().unwrap();
        let call = receiver.receiver.try_recv().unwrap();
        let mut queued = admit(&inbox, "get".into(), vec![], true).unwrap().unwrap();
        drop(call);
        drop(receiver);
        for (reply, method) in [(&mut active, "add"), (&mut queued, "get")] {
            let error = reply.try_recv().unwrap().unwrap_err();
            assert!(error.message.contains(method) && error.message.contains("stopped"));
        }
        let refused = admit(&inbox, "add".into(), vec![], false).unwrap_err();
        assert!(refused.message.contains("stopped"), "{refused}");
    }
}
