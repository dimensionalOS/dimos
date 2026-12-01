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

use std::collections::BTreeSet;
use std::fmt::Display;
use std::future::Future;
use std::io;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

use ciborium::Value;
use serde::de::DeserializeOwned;
use serde::Serialize;
use sha1::{Digest, Sha1};
use tokio::sync::{mpsc, oneshot, Notify};
use tracing::error;

use crate::transport::Transport;

/// `RPC_WIRE_VERSION` in `dimos/protocol/rpc/pubsubrpc.py`.
const RPC_WIRE_VERSION: u64 = 1;
/// `TAG_TUPLE` in `dimos/protocol/encode/cbor.py`, which wraps every python tuple.
const TAG_TUPLE: u64 = 4040;
/// `LCM_MAX_CHANNEL_NAME_LENGTH` in `dimos/constants.py`.
const LCM_MAX_CHANNEL_NAME_LENGTH: usize = 63;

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

impl RpcCall {
    /// Send `reply` to the caller, when one waits for it.
    pub(crate) fn respond(self, reply: RpcReply) {
        if let Err(e) = &reply {
            error!(method = %self.method, error = %e, "rpc failed");
        }
        if let Some(tx) = self.reply {
            let _ = tx.send(reply);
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
    receiver: mpsc::Receiver<RpcCall>,
}

impl RpcInbox {
    pub(crate) fn new(queue_size: usize) -> (mpsc::Sender<RpcCall>, Self) {
        let (tx, receiver) = mpsc::channel(queue_size);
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

/// The rpc that runs the module's `start` hook, called by the python wrapper's `start()`.
pub const LIFECYCLE_START: &str = "_native_start";
/// The rpc that runs the module's `stop` hook and ends the module, called by the wrapper's `stop()`.
pub const LIFECYCLE_STOP: &str = "_native_stop";

/// The launch line's `rpc` section: where to serve, and whether the wrapper drives start/stop.
#[derive(Debug, PartialEq)]
pub(crate) struct RpcWiring {
    pub(crate) name: String,
    pub(crate) lifecycle: bool,
    /// `rpc_queue_size` in the wrapper's config: calls that may wait while the module is busy.
    pub(crate) queue_size: usize,
}

/// `READY_FD_ENV` in `dimos/core/native_module.py`: the pipe the wrapper's start() waits on.
const READY_FD_ENV: &str = "DIMOS_READY_FD";

/// The wrapper's ready pipe, taken at launch so nothing the module spawns inherits it.
static READY_PIPE: std::sync::Mutex<Option<std::fs::File>> = std::sync::Mutex::new(None);

/// Take the ready pipe out of the environment, as a close-on-exec handle; call before other threads read the environment.
pub(crate) fn take_ready_pipe() -> io::Result<()> {
    let Ok(fd) = std::env::var(READY_FD_ENV) else {
        return Ok(());
    };
    std::env::remove_var(READY_FD_ENV);
    let fd: i32 = fd.parse().map_err(|_| {
        io::Error::new(
            io::ErrorKind::InvalidData,
            format!("{READY_FD_ENV}={fd} is not an fd"),
        )
    })?;
    *READY_PIPE.lock().expect("ready pipe lock") = Some(open_ready_pipe(fd)?);
    Ok(())
}

#[cfg(unix)]
fn open_ready_pipe(fd: i32) -> io::Result<std::fs::File> {
    use std::os::fd::FromRawFd;
    // SAFETY: the wrapper passed this fd for us alone, and the env var is gone, so nothing else claims it.
    let inherited = unsafe { std::fs::File::from_raw_fd(fd) };
    // try_clone dups with close-on-exec; dropping `inherited` closes the inheritable original.
    inherited.try_clone()
}

#[cfg(not(unix))]
fn open_ready_pipe(_fd: i32) -> io::Result<std::fs::File> {
    Err(io::Error::new(
        io::ErrorKind::Unsupported,
        format!("{READY_FD_ENV} needs a unix pipe"),
    ))
}

/// Tell the wrapper the rpcs are served: one byte on its ready pipe, then close it.
pub(crate) fn signal_ready() -> io::Result<()> {
    use std::io::Write;
    match READY_PIPE.lock().expect("ready pipe lock").take() {
        Some(mut pipe) => pipe.write_all(b"\n"),
        None => Ok(()),
    }
}

/// The `rpc` section, after checking the wrapper's @native_rpc methods against the module's. None when unused.
pub(crate) fn rpc_wiring_from_launch(
    launch: &serde_json::Value,
    methods: &[&str],
) -> io::Result<Option<RpcWiring>> {
    let invalid = |msg: String| io::Error::new(io::ErrorKind::InvalidData, msg);
    let rpc = launch.get("rpc").filter(|v| !v.is_null());
    let declared: BTreeSet<&str> = rpc
        .and_then(|rpc| rpc.get("methods"))
        .and_then(|m| m.as_array())
        .map(|m| m.iter().filter_map(|v| v.as_str()).collect())
        .unwrap_or_default();
    let served: BTreeSet<&str> = methods.iter().copied().collect();
    if rpc.is_none() && !served.is_empty() {
        return Err(invalid(format!(
            "the module serves #[rpc_methods] {served:?}, but its launch line has no rpc section \
             (a baked host does not serve rpcs yet)"
        )));
    }
    if declared != served {
        return Err(invalid(format!(
            "the python wrapper's @native_rpc methods {declared:?} do not match the module's \
             #[rpc_methods] {served:?}"
        )));
    }
    let lifecycle = rpc
        .and_then(|rpc| rpc.get("lifecycle"))
        .and_then(|l| l.as_bool())
        .unwrap_or(false);
    if served.is_empty() && !lifecycle {
        return Ok(None);
    }
    let name = rpc
        .and_then(|rpc| rpc.get("name"))
        .and_then(|n| n.as_str())
        .ok_or_else(|| {
            invalid("launch config has no rpc.name to serve the module's rpcs at".into())
        })?;
    let queue_size = rpc
        .and_then(|rpc| rpc.get("queue_size"))
        .and_then(|q| q.as_u64())
        .filter(|&q| q >= 1)
        .ok_or_else(|| invalid("launch config has no rpc.queue_size of at least 1".into()))?;
    Ok(Some(RpcWiring {
        name: name.to_string(),
        lifecycle,
        queue_size: queue_size as usize,
    }))
}

/// Whether `a` and `b` hold the same names; `const` for `#[derive(Module)]`'s Cargo.toml check.
pub const fn same_names(a: &[&str], b: &[&str]) -> bool {
    a.len() == b.len() && all_in(a, b) && all_in(b, a)
}

const fn all_in(needles: &[&str], haystack: &[&str]) -> bool {
    let mut i = 0;
    while i < needles.len() {
        let mut found = false;
        let mut j = 0;
        while j < haystack.len() {
            if str_eq(needles[i], haystack[j]) {
                found = true;
            }
            j += 1;
        }
        if !found {
            return false;
        }
        i += 1;
    }
    true
}

const fn str_eq(a: &str, b: &str) -> bool {
    let (a, b) = (a.as_bytes(), b.as_bytes());
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if a[i] != b[i] {
            return false;
        }
        i += 1;
    }
    true
}

/// `LCMRPC.topicgen`: `/rpc/<name>/req|res`, hashing a name too long for LCM.
pub(crate) fn lcm_rpc_topic(name: &str, response: bool) -> String {
    let suffix = if response { "res" } else { "req" };
    let topic = format!("/rpc/{name}/{suffix}");
    if topic.len() > LCM_MAX_CHANNEL_NAME_LENGTH {
        format!("/rpc/{}/{suffix}", short_id(name))
    } else {
        topic
    }
}

/// `dimos.utils.generic.short_id`: the first 16 bytes of the sha1, in base62, first 18 digits.
fn short_id(from: &str) -> String {
    const ALPHABET: &[u8] = b"0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ";
    const MIN_CHARS: usize = 18;
    let digest = Sha1::digest(from.as_bytes());
    let mut num = u128::from_be_bytes(digest[..16].try_into().expect("sha1 is 20 bytes"));
    let mut chars = Vec::new();
    while num > 0 || chars.len() < MIN_CHARS {
        chars.push(ALPHABET[(num % 62) as usize]);
        num /= 62;
    }
    chars.reverse();
    chars.truncate(MIN_CHARS);
    String::from_utf8(chars).expect("base62 is ascii")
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

/// Wait until every owed reply is sent, or its call was dropped unanswered.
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

/// Queue a call without waiting (a full inbox refuses it as busy); Some(answer) when the caller waits.
pub(crate) fn admit(
    inbox: &mpsc::Sender<RpcCall>,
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
    match inbox.try_send(call) {
        Ok(()) => Ok(rx),
        Err(mpsc::error::TrySendError::Full(call)) => Err(RpcError::new(format!(
            "{} refused: the module is still busy with earlier calls",
            call.method
        ))),
        Err(mpsc::error::TrySendError::Closed(call)) => Err(RpcError::new(format!(
            "{} refused: the module has stopped",
            call.method
        ))),
    }
}

/// `PubSubRPCMixin.serve_rpc` over a plain pubsub transport.
pub(crate) async fn serve_over_pubsub<T: Transport>(
    transport: Arc<T>,
    name: String,
    method: String,
    inbox: mpsc::Sender<RpcCall>,
) -> io::Result<()> {
    let runtime = tokio::runtime::Handle::current();
    let response_topic = lcm_rpc_topic(&name, true);
    let request_topic = lcm_rpc_topic(&name, false);
    let publisher = Arc::clone(&transport);
    let on_request = move |data: &[u8]| {
        let Some((id, body)) = parse_request(data, &name) else {
            return;
        };
        let admitted = admit(&inbox, method.clone(), body, id.is_some());
        let Some(id) = id else {
            if let Err(e) = admitted {
                error!(error = %e, "dropped a call_nowait");
            }
            return;
        };
        let (publisher, topic) = (Arc::clone(&publisher), response_topic.clone());
        let pending = PendingReply::new();
        runtime.spawn(async move {
            let _pending = pending;
            let reply = match admitted {
                Ok(answer) => match answer.expect("a call with an id waits").await {
                    Ok(reply) => reply,
                    // The module stopped before answering.
                    Err(_) => return,
                },
                Err(busy) => Err(busy),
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
    fn short_names_keep_their_topic() {
        assert_eq!(
            lcm_rpc_topic("gain/set_gain", false),
            "/rpc/gain/set_gain/req"
        );
        assert_eq!(
            lcm_rpc_topic("gain/set_gain", true),
            "/rpc/gain/set_gain/res"
        );
    }

    #[test]
    fn long_names_hash_like_python() {
        // python -c "from dimos.utils.generic import short_id; print(short_id('a'*70))"
        let name = "a".repeat(70);
        assert_eq!(
            lcm_rpc_topic(&name, false),
            format!("/rpc/{}/req", short_id(&name))
        );
        assert_eq!(short_id(&name), PYTHON_SHORT_ID_OF_70_AS);
    }

    const PYTHON_SHORT_ID_OF_70_AS: &str = "7e0J31ZHx45BHT4BU2";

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

    #[test]
    fn the_launch_rpc_section_must_match_the_served_methods() {
        let launch =
            serde_json::json!({"rpc": {"name": "gain", "methods": ["set_gain"], "queue_size": 3}});
        let wiring = rpc_wiring_from_launch(&launch, &["set_gain"]).unwrap();
        assert_eq!(
            wiring,
            Some(RpcWiring {
                name: "gain".into(),
                lifecycle: false,
                queue_size: 3
            })
        );
        assert!(rpc_wiring_from_launch(&launch, &[]).is_err());
        assert!(rpc_wiring_from_launch(&serde_json::json!({}), &["set_gain"]).is_err());
        assert_eq!(
            rpc_wiring_from_launch(&serde_json::json!({}), &[]).unwrap(),
            None
        );
    }

    #[test]
    fn a_lifecycle_alone_still_needs_an_address() {
        let launch = serde_json::json!({"rpc": {"name": "gain", "methods": [], "lifecycle": true, "queue_size": 3}});
        let wiring = rpc_wiring_from_launch(&launch, &[]).unwrap();
        assert_eq!(
            wiring,
            Some(RpcWiring {
                name: "gain".into(),
                lifecycle: true,
                queue_size: 3
            })
        );
        let nameless =
            serde_json::json!({"rpc": {"methods": [], "lifecycle": true, "queue_size": 3}});
        assert!(rpc_wiring_from_launch(&nameless, &[]).is_err());
        let no_queue =
            serde_json::json!({"rpc": {"name": "gain", "methods": [], "lifecycle": true}});
        assert!(rpc_wiring_from_launch(&no_queue, &[]).is_err());
    }

    #[test]
    fn a_full_inbox_refuses_calls_instead_of_queueing_them() {
        let (inbox, _receiver) = RpcInbox::new(3);
        for _ in 0..3 {
            assert!(admit(&inbox, "add".into(), vec![], true).is_ok());
        }
        let refused = admit(&inbox, "add".into(), vec![], true).unwrap_err();
        assert!(refused.message.contains("busy"), "{refused}");
    }

    #[test]
    fn a_stopped_module_refuses_calls() {
        let (inbox, receiver) = RpcInbox::new(3);
        drop(receiver);
        let refused = admit(&inbox, "add".into(), vec![], false).unwrap_err();
        assert!(refused.message.contains("stopped"), "{refused}");
    }

    #[test]
    fn same_names_ignores_order() {
        assert!(same_names(&["a", "b"], &["b", "a"]));
        assert!(!same_names(&["a"], &["a", "b"]));
        assert!(!same_names(&["a", "c"], &["a", "b"]));
    }
}
