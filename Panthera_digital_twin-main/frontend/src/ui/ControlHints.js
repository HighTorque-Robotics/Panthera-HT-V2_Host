const hints = {
    'connection-indicator': 'Show or hide robot connection settings',
    'show-visual': 'Show or hide the robot model',
    'show-collision': 'Show or hide collision geometry',
    'toggle-axes-btn': 'Show or hide joint axes',
    'toggle-shadow': 'Toggle shadows',
    'toggle-files-panel': 'Show or hide model files',
    'toggle-joints-panel': 'Show or hide joint and gripper controls',
    'toggle-model-tree': 'View how links and joints connect',
    'toggle-fk-panel': 'View the end-effector pose, external forces, and joint status',
    'theme-toggle': 'Switch between light and dark themes',
    'script-control-btn': 'Show or hide SDK scripts',
    'server-url': 'Enter the robot server address and port',
    'connect-btn': 'Connect to the robot server',
    'disconnect-btn': 'Disconnect this page. The server will keep running.',
    'unit-rad': 'Display and enter joint angles in radians',
    'unit-deg': 'Use degrees for joint angles. The gripper stays in radians.',
    'reset-joints-btn': 'Move all six joints to zero immediately. The gripper stays in place.',
    'close-gripper-btn': 'Close the gripper immediately. The arm stays in place.',
    'wp-add': 'Record the current joint and gripper positions. Save up to 6 waypoints.',
    'wp-clear': 'Clear all recorded waypoints',
    'wp-go-first': 'Move the arm and gripper to the first waypoint immediately',
    'wp-run': 'Play back arm and gripper motion through at least 2 waypoints',
    'wp-stop': 'Stop trajectory playback',
    'script-refresh-btn': 'Reload the list of SDK scripts from the server',
    'script-run-btn': 'Run the selected script. This may move the physical robot.',
    'script-stop-btn': 'Stop the script and hold the current pose in Position mode',
};

const modes = {
    position: 'Switch to Position mode to set and send joint and gripper targets',
    gravity_comp: 'Enable gravity compensation to guide the arm by hand',
    gravity_friction: 'Compensate for gravity and friction to reduce resistance during hand guidance',
    impedance: 'Let the arm yield to external forces in Impedance mode',
};

const controls = {
    '.panel-close-btn': 'Close this panel',
    '.floating-panel-header': 'Drag the header to move the panel or an edge to resize it',
    '.joint-limit-min': 'Edit the lower limit of this slider',
    '.joint-limit-max': 'Edit the upper limit of this slider',
    '.joint-velocity-slider, .joint-velocity-value': 'Set the speed for Send Position (rad/s)',
    '.joint-send-button': 'Send the edited joint and gripper targets immediately',
    '.joint-temperature-label': 'Motor driver MOSFET temperature (°C)',
    '.load-files-btn': 'Select one or more local model files',
    '.load-folder-btn': 'Select a folder containing the model and its assets',
    '.position-mode-locked .floating-panel-content': 'Switch to Position mode to control the arm and gripper',
    '.waypoints-lock-overlay': 'Waypoints are unavailable in Impedance mode',
    '#wp-list > div:has(span)': 'Joint angles (rad), gripper opening (G, rad), and duration (s)',
};

const selector = ['button', 'input', '[title]', '.mode-btn', '.joint-info-row',
    '.tree-item-header', '.script-list-item', '.graph-node:not(.ground-node)', ...Object.keys(controls)].join(',');

function describe(el) {
    if (el.id === 'script-stop-btn' && el.textContent.includes('Retry')) return 'Retry holding the current arm and gripper positions';
    if (Object.hasOwn(hints, el.id)) return hints[el.id];
    if (el.matches('.mode-btn')) return modes[el.dataset.mode];
    if (el.matches('.joint-info-row, .joint-temperatures span')) {
        const index = el.matches('button') ? Number(el.dataset.infoJoint) : [...el.parentElement.children].indexOf(el);
        const name = index === 6 ? 'Gripper' : 'J' + (index + 1);
        return el.matches('button') ? name + ' velocity, torque, and angle change over time'
            : name + ' driver MOSFET temperature (°C)';
    }
    if (el.matches('.joint-slider, .joint-value-input')) {
        const target = el.closest('.gripper-control') ? 'gripper opening' : 'joint angle';
        return el.closest('.connected-mode') ? 'Set the ' + target + ', then click Send Position to move'
            : 'Adjust the ' + target + ' in the model';
    }
    if (el.matches('.graph-node')) return 'Select link ' + el.querySelector('text').textContent;
    if (el.matches('.tree-item-header')) return el.parentElement.matches('.folder') ? 'Expand or collapse this folder' : 'Select this file';
    if (el.matches('.script-list-item')) return 'Select ' + el.dataset.script + ', then click Run to start';
    if (el.matches('#wp-list span[title]')) return 'Gripper opening at this waypoint (rad)';
    for (const [rule, text] of Object.entries(controls)) {
        if (el.matches(rule)) return text;
    }
    return el.title || el.getAttribute('aria-label') || el.textContent.trim();
}

// Delegate events because joint, waypoint and script controls are rebuilt at runtime.
export function installControlHints() {
    const tip = document.createElement('div');
    tip.id = 'control-hint';
    tip.setAttribute('role', 'tooltip');
    tip.hidden = true;
    document.body.appendChild(tip);
    let active, timer, title;

    function hide() {
        clearTimeout(timer);
        if (!active) return;
        if (title && !active.hasAttribute('title')) active.title = title;
        if (active.getAttribute('aria-describedby') === tip.id) active.removeAttribute('aria-describedby');
        tip.hidden = true;
        active = null;
    }

    function show(event) {
        const el = event.target.closest(selector);
        if (!el || el === active) return;
        hide();
        const text = describe(el);
        if (!text) return;
        active = el;
        title = el.getAttribute('title');
        if (title) el.removeAttribute('title');
        timer = setTimeout(() => {
            if (!el.getClientRects().length) return hide();
            const rect = el.getBoundingClientRect();
            tip.textContent = text;
            tip.hidden = false;
            if (!el.hasAttribute('aria-describedby')) el.setAttribute('aria-describedby', tip.id);
            const x = rect.left + (rect.width - tip.offsetWidth) / 2;
            const y = rect.bottom + 8 + tip.offsetHeight <= innerHeight ? rect.bottom + 8 : rect.top - tip.offsetHeight - 8;
            tip.style.left = Math.max(8, Math.min(x, innerWidth - tip.offsetWidth - 8)) + 'px';
            tip.style.top = Math.max(8, y) + 'px';
        }, 350);
    }

    document.addEventListener('pointerover', event => {
        if (!event.buttons && event.pointerType !== 'touch') show(event);
    }, true);
    document.addEventListener('pointerout', event => {
        if (active && !active.contains(event.relatedTarget)) hide();
    }, true);
    document.addEventListener('focusin', event => {
        if (event.target.matches(':focus-visible')) show(event);
    });
    document.addEventListener('focusout', hide);
    document.addEventListener('pointerdown', hide, true);
    document.addEventListener('keydown', hide, true);
    window.addEventListener('scroll', hide, true);
    window.addEventListener('resize', hide);
    window.addEventListener('blur', hide);
}
