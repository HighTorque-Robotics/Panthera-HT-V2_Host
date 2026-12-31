// Buffer two 30 Hz measurements to absorb uneven delivery without predicting motion.
const DELAY_MS = 2 * 1000 / 30;
const GAP_MS = 250;

export class TrajectoryPlayback {
    constructor() {
        this.reset();
    }

    reset() {
        this.samples = [];
    }

    // Return true while the animation loop owns the arm and gripper pose.
    push(state, localScriptRunning = false, now = performance.now()) {
        const { timestamp, gripper_position, control_mode } = state;
        const scriptRunning = state.script_running ?? localScriptRunning;
        // Scripts can take over from any mode. Keep hand-guided feedback immediate.
        if (!scriptRunning && control_mode !== 'position' && control_mode !== 'trajectory') {
            if (this.samples.length) this.reset();
            return false;
        }

        if (!state.positions?.length || !state.positions.every(Number.isFinite)) return true;
        const positions = state.positions.slice();
        // Missing gripper feedback must not reset arm playback or imply a closed jaw.
        if (Number.isFinite(gripper_position)) positions.push(gripper_position);
        else if (this.samples.at(-1)?.positions.length === positions.length + 1) {
            positions.push(this.samples.at(-1).positions.at(-1));
        }
        const time = Number.isFinite(timestamp) ? timestamp * 1000 : now;
        const last = this.samples.at(-1);
        if (last && (now - last.arrival > GAP_MS || time - last.time > GAP_MS ||
            positions.length !== last.positions.length)) {
            this.reset();
        }

        // Keep a single display clock through trajectory/script completion and Position holds.
        if (!this.samples.length) this.origin = now - time + DELAY_MS;
        else if (time <= last.time) return true;

        this.samples.push({ time, arrival: now, positions });
        if (this.samples.length > 12) this.samples.shift();
        return true;
    }

    sample(now = performance.now()) {
        const frames = this.samples;
        if (!frames.length) return null;
        const time = now - this.origin;
        const latest = frames.at(-1);
        if (now - latest.arrival > GAP_MS) {
            this.reset();
            return latest.positions;
        }
        // Blend a centered interval inside the existing buffer. This attenuates
        // alternating short/long SDK steps without shifting constant-speed motion.
        const radius = Math.min(DELAY_MS / 2, time - frames[0].time, latest.time - time);
        const center = this.interpolate(time);
        if (radius <= 0) return center;
        const left = this.interpolate(time - radius);
        const right = this.interpolate(time + radius);
        return center.map((pos, i) => (left[i] + 2 * pos + right[i]) / 4);
    }

    interpolate(time) {
        const frames = this.samples;
        if (time <= frames[0].time) return frames[0].positions;
        const index = frames.findIndex(frame => frame.time >= time);
        if (index < 0) return frames.at(-1).positions;
        const a = frames[index - 1], b = frames[index];
        const weight = (time - a.time) / (b.time - a.time);
        return a.positions.map((pos, i) => pos + weight * (b.positions[i] - pos));
    }
}
