import * as d3 from 'd3';

const METRICS = [
    {key: 'velocity', label: 'Velocity (rad/s)', limit: 0.2},
    {key: 'torque', label: 'Torque (N\u00b7m)', limit: 0.5},
    {key: 'angle', label: 'Angle change (deg)', limit: 1}
];

export class JointInfoChart {
    constructor() {
        this.samples = [];
        this.startedAt = null;
        this.joint = 0;
        this.basePlotSize = null;
        this.timeRange = 5;
    }

    init(panelManager) {
        this.panelManager = panelManager;
        this.temperatureCells = document.querySelectorAll('.joint-temperatures span');
        this.panel = document.createElement('div');
        this.panel.id = 'floating-joint-info-panel';
        this.panel.className = 'floating-panel hidden';
        this.panel.setAttribute('role', 'dialog');
        this.panel.setAttribute('aria-labelledby', 'joint-info-title');
        this.panel.innerHTML = `
            <div class="floating-panel-header">
                <span id="joint-info-title"></span>
                <button type="button" class="panel-close-btn" aria-label="Close" title="Close">&times;</button>
            </div>
            <div class="floating-panel-content">${METRICS.map(metric => `
                <section class="joint-info-metric" data-metric="${metric.key}">
                    <div class="joint-info-heading"><span>${metric.label}</span><output>--</output></div>
                    <svg class="joint-info-chart" role="img" aria-label="${metric.label}"></svg>
                </section>`).join('')}
            </div>`;
        document.body.appendChild(this.panel);
        panelManager.registerPanel(this.panel.id);
        this.panel.querySelector('button').addEventListener('click', () => panelManager.hidePanel(this.panel.id));
        this.resizeObserver = new ResizeObserver(() => this.render());
        this.resizeObserver.observe(this.panel);
        document.querySelectorAll('[data-info-joint]').forEach(button => {
            button.addEventListener('click', () => {
                this.joint = Number(button.dataset.infoJoint);
                this.panel.querySelector('#joint-info-title').textContent = `${this.joint === 6 ? 'Gripper' : `J${this.joint + 1}`} Joint info`;
                panelManager.showPanel(this.panel.id);
                // Keep the restored size, but center each selection after a drag.
                this.panel.style.inset = '';
                this.panel.style.transform = '';
                const highest = Math.max(50, ...Array.from(document.querySelectorAll('.floating-panel'),
                    panel => parseInt(getComputedStyle(panel).zIndex, 10) || 50));
                this.panel.style.zIndex = highest + 1;
                this.render();
            });
        });
    }

    updateTemperatures(values) {
        this.temperatureCells?.forEach((cell, index) => {
            const value = values?.[index];
            const text = Number.isFinite(value) ? value.toFixed(1) : '—';
            if (cell.textContent !== text) cell.textContent = text;
        });
    }

    reset() {
        this.updateTemperatures();
        this.samples = [];
        this.startedAt = null;
        this.render();
    }

    addSample(values, now = performance.now()) {
        if (this.startedAt === null) this.startedAt = now;
        const time = (now - this.startedAt) / 1000;
        this.samples.push({time, values: Object.fromEntries(METRICS.map(({key}) => [key, values[key].slice()]))});
        this.samples = this.samples.filter(sample => sample.time >= time - Math.max(60, this.timeRange));
        this.render();
    }

    render() {
        if (!this.panel || !this.panelManager.isPanelVisible(this.panel.id)) return;
        METRICS.forEach(metric => {
            const section = this.panel.querySelector(`[data-metric="${metric.key}"]`);
            const svg = d3.select(section.querySelector('svg'));
            const width = section.querySelector('svg').clientWidth;
            const height = section.querySelector('svg').clientHeight;
            if (width <= 64 || height <= 58) return;
            const right = width - 16;
            const bottom = height - 38;
            const plotWidth = right - 48;
            const plotHeight = bottom - 10;
            if (!this.basePlotSize) this.basePlotSize = {width: plotWidth, height: plotHeight};
            // One SVG unit equals one CSS pixel; resizing reveals more data without stretching it.
            svg.attr('viewBox', `0 0 ${width} ${height}`);
            this.timeRange = 5 * plotWidth / this.basePlotSize.width;
            const end = Math.max(this.timeRange, this.samples.at(-1)?.time ?? 0);
            const start = end - this.timeRange;
            const ticks = d3.range(Math.ceil(start * 2) / 2, end + 0.00001, 0.5);
            const valueOf = sample => sample.values[metric.key][this.joint];
            const minimumLimit = metric.limit * plotHeight / this.basePlotSize.height;
            const peak = d3.max(this.samples, sample =>
                sample.time >= start && sample.time <= end && Number.isFinite(valueOf(sample))
                    ? Math.abs(valueOf(sample)) : 0) ?? 0;
            const paddedPeak = peak * 1.1;
            const step = paddedPeak > 0 ? d3.tickStep(0, paddedPeak, 4) : 1;
            const limit = Math.max(minimumLimit, Math.ceil(paddedPeak / step) * step);
            const x = d3.scaleLinear().domain([start, end]).range([48, right]);
            const y = d3.scaleLinear().domain([-limit, limit]).range([bottom, 10]);
            svg.selectAll('*').remove();
            const yTicks = [-limit, 0, limit];
            svg.append('g').attr('class', 'joint-info-grid').attr('transform', `translate(0,${bottom})`)
                .call(d3.axisBottom(x).tickValues(ticks).tickSize(-plotHeight).tickFormat(''));
            svg.append('g').attr('class', 'joint-info-grid').attr('transform', 'translate(48,0)')
                .call(d3.axisLeft(y).tickValues(yTicks).tickSize(-plotWidth).tickFormat(''));
            svg.append('g').attr('class', 'joint-info-time-axis').attr('transform', `translate(0,${bottom})`)
                .call(d3.axisBottom(x).tickValues(ticks).tickFormat(''));
            svg.append('g').attr('transform', 'translate(48,0)')
                .call(d3.axisLeft(y).tickValues(yTicks).tickFormat(d3.format('.2~f')));
            svg.append('text').attr('x', (48 + right) / 2).attr('y', height - 3).attr('text-anchor', 'middle').text('0.5 s / div');
            const clipId = `joint-info-clip-${metric.key}`;
            svg.append('defs').append('clipPath').attr('id', clipId).append('rect')
                .attr('x', 48).attr('y', 10).attr('width', plotWidth).attr('height', plotHeight);
            const plot = svg.append('g').attr('clip-path', `url(#${clipId})`);
            const segments = [];
            let segment = null;
            this.samples.forEach((sample, index) => {
                if (!Number.isFinite(valueOf(sample))) { segment = null; return; }
                if (!segment || (index && sample.time - this.samples[index - 1].time > 0.5)) {
                    segment = [];
                    segments.push(segment);
                }
                segment.push(sample);
            });
            const line = d3.line().x(sample => x(sample.time)).y(sample => y(valueOf(sample)));
            plot.selectAll('.joint-info-curve').data(segments).join('path').attr('class', 'joint-info-curve')
                .attr('d', line).attr('fill', 'none').attr('stroke', '#34c759').attr('stroke-width', 2)
                .attr('vector-effect', 'non-scaling-stroke');
            const latest = this.samples.at(-1);
            const value = latest && valueOf(latest);
            section.querySelector('output').textContent = Number.isFinite(value) ? (Math.abs(value) < 0.005 ? 0 : value).toFixed(2) : '--';
            if (Number.isFinite(value)) plot.append('circle').attr('cx', x(latest.time)).attr('cy', y(value)).attr('r', 2.5).attr('fill', '#34c759');
        });
    }
}
