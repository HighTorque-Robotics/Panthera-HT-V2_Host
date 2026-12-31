import test from 'node:test';
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import vm from 'node:vm';
import * as THREE from 'three';
import {JointInfoChart} from '../src/ui/JointInfoChart.js';

test('joint telemetry keeps extra history for resizing and owns its data', () => {
    const chart = new JointInfoChart();
    const data = {velocity: Array(7).fill(0.2), torque: Array(7).fill(-0.3), angle: Array(7).fill(0.5)};
    for (let i = 0; i <= 1440; i++) chart.addSample(data, i * 50);
    data.velocity[6] = 99;
    assert.equal(chart.timeRange, 5);
    assert.equal(chart.samples[0].time, 12);
    assert.equal(chart.samples.at(-1).time, 72);
    assert.equal(chart.samples.at(-1).values.velocity[6], 0.2);
    chart.reset();
    assert.equal(chart.samples.length, 0);
    assert.equal(chart.startedAt, null);
});

test('velocity and torque stream immediately; arm and gripper angles start after one second', async () => {
    const source = await readFile(new URL('../src/main.js', import.meta.url), 'utf8');
    let now = 0;
    const context = vm.createContext({THREE, performance: {now: () => now}});
    vm.runInContext(source.slice(source.indexOf('class DigitalTwinApp'), source.indexOf('// Create and start application')) + '\nglobalThis.App = DigitalTwinApp;', context);
    const app = Object.create(context.App.prototype);
    app.jointInfoChart = new JointInfoChart();
    const feedback = {
        control_mode: 'position', positions: Array(6).fill(0.3),
        velocities: Array(6).fill(0.1), torques: Array(6).fill(-0.2),
        gripper_telemetry: {position: 0.6, velocity: 0.25, torque: -0.15}
    };
    const latest = () => app.jointInfoChart.samples.at(-1).values;
    app.updateJointInfo(feedback);
    assert.equal(latest().velocity[6], 0.25);
    assert.equal(latest().torque[6], -0.15);
    assert.ok(latest().angle.every(value => value === null));
    now = 999;
    app.updateJointInfo(feedback);
    assert.ok(latest().angle.every(value => value === null));
    now = 1000;
    app.updateJointInfo(feedback);
    assert.ok(latest().angle.every(value => value === 0));
    feedback.positions[1] += Math.PI / 360;
    feedback.gripper_telemetry.position -= Math.PI / 180;
    now = 1100;
    app.updateJointInfo(feedback);
    assert.ok(Math.abs(latest().angle[1] - 0.5) < 1e-8);
    assert.ok(Math.abs(latest().angle[6] + 1) < 1e-8);
    feedback.control_mode = 'impedance';
    app.updateJointInfo(feedback);
    assert.equal(app.jointInfoChart.samples.length, 1);
    assert.ok(latest().angle.every(value => value === null));
    now = 2100;
    feedback.gripper_telemetry.position = null;
    app.updateJointInfo(feedback);
    assert.equal(latest().angle[6], null);
    assert.equal(latest().angle[1], 0);
    feedback.control_mode = 'gravity_comp';
    app.updateJointInfo(feedback);
    assert.ok(latest().angle.every(value => value === null));
    assert.equal(latest().velocity[6], 0.25);
});

test('temperature row keeps joint order, handles missing feedback and clears on disconnect', () => {
    const chart = new JointInfoChart();
    chart.temperatureCells = Array.from({length: 7}, () => ({textContent: '—'}));
    const values = () => chart.temperatureCells.map(cell => cell.textContent);
    chart.updateTemperatures([30.46, 0, null, NaN, 32, undefined, 26.4]);
    assert.deepEqual(values(), ['30.5', '0.0', '—', '—', '32.0', '—', '26.4']);
    chart.updateTemperatures([32]);
    assert.deepEqual(values(), ['32.0', ...Array(6).fill('—')]);
    chart.reset();
    assert.deepEqual(values(), Array(7).fill('—'));
});
