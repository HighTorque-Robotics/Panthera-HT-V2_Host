import test from 'node:test';
import assert from 'node:assert/strict';
import { ConnectionUI } from '../src/ui/ConnectionUI.js';
import { TrajectoryPlayback } from '../src/ui/TrajectoryPlayback.js';

test('Add Current snapshots the measured gripper including zero and displays the accepted opening', () => {
    const sent = [];
    const state = { positions: Array(6).fill(0.1), gripper_position: 0 };
    const ui = new ConnectionUI({
        isConnected: () => true, getState: () => state,
        socket: { emit: (...args) => sent.push(args) },
    });
    ui.addWaypoint();
    state.positions[0] = 0.7;
    assert.deepEqual(sent, [['add_waypoint', { positions: Array(6).fill(0.1), gripper_position: 0, duration: 1 }]]);
    const list = {};
    const original = globalThis.document;
    globalThis.document = { getElementById: id => id === 'wp-list' ? list : null, querySelectorAll: () => [] };
    try {
        ui.waypoints = [sent[0][1]];
        ui.updateWaypointUI();
        assert.match(list.innerHTML, /G 0\.00/);
    } finally {
        globalThis.document = original;
    }
});

test('arm and gripper render at the same playback time without changing recorded data', () => {
    const playback = new TrajectoryPlayback();
    const first = { control_mode: 'trajectory', timestamp: 1, positions: Array(6).fill(0), gripper_position: 1.8 };
    playback.push(first, false, 0);
    playback.push({ control_mode: 'trajectory', timestamp: 1.04, positions: Array(6).fill(1), gripper_position: 0 }, false, 40);
    const frame = playback.sample(20 + 2000 / 30);
    assert.ok(Math.abs(frame[0] - 0.5) < 1e-6);
    assert.ok(Math.abs(frame[6] - 0.9) < 1e-6);
    assert.equal(first.positions.length, 6);
    assert.equal(first.gripper_position, 1.8);
});
