import test from 'node:test';
import assert from 'node:assert/strict';
import { ScriptControlUI } from '../src/ui/ScriptControlUI.js';

test('failed Position hold is visible and can be retried from Scripts', async t => {
    const errors = [];
    const ui = new ScriptControlUI(null, { isConnected: () => true, onError: e => errors.push(e.message) });
    const elements = { '#script-output': {}, '#script-stop-btn': {}, '#script-run-btn': {}, '#script-status-text': {} };
    ui.panel = { querySelector: key => elements[key] };
    ui.syncOutputPolling = () => {};
    ui.running = true;
    ui.selectedScript = '1_Joint_Vel_control.py';
    let error = 'No fresh feedback';
    t.mock.method(globalThis, 'fetch', async url => {
        if (url === '/api/scripts/stop') return { json: () => ({ success: !error, error }) };
        if (url === '/api/scripts/log') return { ok: true, text: () => error || 'Holding' };
        return { json: () => ({ running: !!error, hold_error: error }) };
    });
    await ui.stopScript();
    await ui.updateOutput();
    assert.deepEqual(errors, [error]);
    assert.equal(elements['#script-status-text'].textContent, 'Position hold failed');
    assert.equal(elements['#script-stop-btn'].textContent, 'Retry hold');
    assert.equal(elements['#script-stop-btn'].disabled, false);
    assert.equal(elements['#script-run-btn'].disabled, true);
    error = null;
    await ui.stopScript();
    await ui.updateOutput();
    assert.equal(elements['#script-status-text'].textContent, 'Idle');
    assert.equal(elements['#script-run-btn'].disabled, false);
    assert.equal(elements['#script-stop-btn'].disabled, true);
});
