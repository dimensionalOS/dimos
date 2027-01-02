import assert from "node:assert/strict";
import test from "node:test";

import { scheduleTrackingFrame } from "./static/tracking_timing.mjs";

function countTrackingFrames(displayHz, seconds) {
    let deadline = null;
    let count = 0;
    for (let frame = 0; frame < displayHz * seconds; frame++) {
        const result = scheduleTrackingFrame(frame * 1000 / displayHz, deadline);
        deadline = result.nextDeadline;
        if (result.send) count++;
    }
    return count;
}

test("phase pacing averages 50 Hz at common headset refresh rates", () => {
    for (const hz of [72, 90, 120]) {
        assert.equal(countTrackingFrames(hz, 10), 500);
    }
});

test("a render stall schedules one current frame without a catch-up burst", () => {
    const first = scheduleTrackingFrame(0, null);
    const afterStall = scheduleTrackingFrame(1000, first.nextDeadline);
    const nextRender = scheduleTrackingFrame(1001, afterStall.nextDeadline);

    assert.equal(first.send, true);
    assert.equal(afterStall.send, true);
    assert.equal(afterStall.nextDeadline, 1020);
    assert.equal(nextRender.send, false);
});

test("SONIC publishes the viewer and both hands with the same capture time", async () => {
    const { readFile } = await import("node:fs/promises");
    const { runInNewContext } = await import("node:vm");
    const source = await readFile(new URL("./static/teleop.js", import.meta.url), "utf8");
    const packets = [];
    class Message {
        constructor(fields) { Object.assign(this, fields); }
        encode() { return this; }
    }
    const viewer = { transform: { position: { y: 1.6 }, orientation: { w: 1 } } };
    const frame = {
        session: { inputSources: ["left", "right"].map(handedness => ({ handedness, gripSpace: {} })) },
        getPose: () => viewer,
    };
    const context = {
        window: { addEventListener() {} },
        document: { getElementById: () => ({}) },
        WebSocket: { OPEN: 1 },
        socket: { readyState: 1, bufferedAmount: 0, send: packet => packets.push(packet) },
        performance: { timeOrigin: 10000 },
        std_msgs: { Time: Message, Header: Message },
        geometry_msgs: { PoseStamped: Message, Point: Message, Quaternion: Message, Pose: Message },
        scheduleTrackingFrame, frame, viewer,
    };
    runInNewContext(source.replace(/^import .*$/gm, "") + `
        ws = socket;
        webXRClientConfig = { body_tracking_mode: 'off', send_head_pose: true };
        processTracking(25, frame, viewer);
        webXRClientConfig.send_head_pose = false;
        processTracking(45, frame, viewer);
    `, context);
    assert.deepEqual(packets.map(p => [p.header.frame_id, p.header.stamp.sec, p.header.stamp.nsec]), [
        ["head", 10, 25000000], ["left", 10, 25000000], ["right", 10, 25000000],
        ["left", 10, 45000000], ["right", 10, 45000000],
    ]);
});
