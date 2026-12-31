import test from 'node:test';
import assert from 'node:assert/strict';
import { TrajectoryPlayback } from '../src/ui/TrajectoryPlayback.js';

function feedback(ms, value, mode = 'trajectory') {
    return { timestamp: 1700000000 + ms / 1000, positions: [value, -value], control_mode: mode };
}

for (const mode of ['position', 'trajectory']) {
    test(mode + ': uneven 30 Hz feedback produces even 60 Hz motion', () => {
        const playback = new TrajectoryPlayback();
        const jitter = [0, 12, 1, 19, 6];
        let packet = 0;
        for (let frame = 0; frame < 120; frame++) {
            const now = frame * 1000 / 60;
            while (packet * 1000 / 30 + jitter[packet % jitter.length] <= now) {
                const ms = packet * 1000 / 30;
                assert.ok(playback.push(feedback(ms, ms / 1000, mode), false, ms + jitter[packet % jitter.length]));
                packet++;
            }
            const [a, b] = playback.sample(now);
            assert.ok(Math.abs(a - Math.max(0, frame - 4) / 60) < 1e-6);
            assert.equal(a, -b);
        }
    });
}

test('ignore stale packets, hold at the latest measurement, and restart after a feedback gap', () => {
    const playback = new TrajectoryPlayback();
    playback.push(feedback(0, 0), false, 0);
    playback.push(feedback(40, 1), false, 40);
    playback.push(feedback(20, 9), false, 50);
    assert.deepEqual(playback.sample(150), [1, -1]);
    playback.push(feedback(500, 2), false, 500);
    assert.deepEqual(playback.sample(501), [2, -2]);
    assert.deepEqual(playback.sample(800), [2, -2]);
    assert.equal(playback.sample(801), null);
});

test('trajectory completion and subsequent Position motion share a continuous clock', () => {
    const playback = new TrajectoryPlayback();
    playback.push(feedback(40, 1), false, 40);
    playback.push(feedback(80, 2, 'position'), false, 80);
    assert.ok(Math.abs(playback.sample(60 + 2000 / 30)[0] - 1.5) < 0.001);
    assert.deepEqual(playback.sample(150), [2, -2]);
    playback.push(feedback(160, 3, 'position'), false, 160);
    assert.ok(Math.abs(playback.sample(120 + 2000 / 30)[0] - 2.5) < 0.001);
    playback.reset();
    assert.equal(playback.sample(200), null);
});

test('scripts override manual modes only while running, including on older backends', () => {
    const playback = new TrajectoryPlayback();
    for (const mode of ['gravity_comp', 'gravity_friction', 'impedance']) {
        assert.equal(playback.push(feedback(0, 1, mode), false, 0), false);
        assert.ok(playback.push(feedback(40, 1, mode), true, 40));
        assert.ok(playback.push({ ...feedback(80, 0, mode), script_running: true }, false, 80));
        assert.ok(Math.abs(playback.sample(60 + 2000 / 30)[0] - 0.5) < 0.001);
        assert.equal(playback.push({ ...feedback(140, 0, mode), script_running: false }, true, 140), false);
        assert.equal(playback.sample(145), null);
    }
});

test('alternating SDK timing errors are filtered without shifting the gripper ramp', () => {
    const playback = new TrajectoryPlayback();
    const dt = 1000 / 30;
    for (let i = 0; i < 24; i++) {
        const noisy = i * dt + (i % 2 ? 6 : -6);
        const packet = { ...feedback(i * dt, noisy / 1000, 'position'),
            script_running: true, gripper_position: i * 2 / 30 };
        playback.push(packet, false, i * dt);
        if (i < 4) continue;
        const pose = playback.sample(i * dt);
        assert.ok(Math.abs(pose[0] - (i - 2) / 30) < 1e-6);
        assert.ok(Math.abs(pose[2] - (i - 2) * 2 / 30) < 1e-6);
    }
});

test('missing gripper feedback does not close the jaws or flush arm samples', () => {
    const playback = new TrajectoryPlayback();
    playback.push({ ...feedback(0, 0), gripper_position: 1.2 }, false, 0);
    playback.push({ ...feedback(40, 1), gripper_position: null }, false, 40);
    const pose = playback.sample(20 + 2000 / 30);
    assert.ok(Math.abs(pose[0] - 0.5) < 1e-6);
    assert.equal(pose[2], 1.2);
});
