const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { gunzipSync } = require('node:zlib');

const root = path.join(__dirname, '..');
const output = path.join(root, 'res', 'figures');
const radii = [20, 50];
const algorithms = ['Repeated A*', 'Adaptive A*', 'MPAA*'];
const maps = ['Labyrinth', 'ht_0_hightown', 'Moscow_0_512', 'AR0304SR'];
const labels = new Map([['ht_0_hightown', 'Hightown'], ['Moscow_0_512', 'Moscow 512']]);
const palette = {
    ink: '#16293a', muted: '#4b6073', grid: '#dce4ec', neutral: '#6f7e8d',
    mesh: '#00796c', lattice: '#a85520', radius50: '#3e5e9f',
};

function readEpisodes() {
    const file = path.join(root, 'res', 'mesh_robot_1x1_R20_R50.txt.gz');
    const blocks = gunzipSync(fs.readFileSync(file)).toString().replaceAll('\r\n', '\n')
        .split(/^End episode$/m);
    assert.equal(blocks.pop().trim(), '', file);
    assert.equal(blocks.length, 2400, file);
    return blocks.map(block => {
        const header = block.match(/^=== (\S+) \| long (\d+) \| radius (20|50) ===\nVariant: ([0-5])$/m);
        assert(header, `Invalid episode header in ${file}`);
        const [, map, query, radius, variant] = header;
        const fields = Object.fromEntries([...block.matchAll(/^([^:\n]+):[ \t]*(.*)$/gm)]
            .map(([, key, value]) => [key, value.trim()]));
        const number = key => {
            const value = Number(fields[key]);
            assert(fields[key] && Number.isFinite(value) && value >= 0, `Invalid ${key} for ${map}/${query}`);
            return value;
        };
        const algorithm = algorithms[Math.floor(Number(variant) / 2)];
        const graph = Number(variant) % 2 ? 'mesh' : 'lattice';
        assert.equal(fields.Algorithm, `${algorithm}-${graph === 'mesh' ? 'Mesh' : 'Lattice'}`);
        assert(maps.includes(map) && fields.Status);
        return {map, query, radius: Number(radius), algorithm, graph, status: fields.Status,
            time: number('Search + reconstruction (s)'), steps: number('Search steps'),
            checks: number('Planner collision checks'), replans: number('Replans')};
    });
}

const episodes = readEpisodes();
const groups = [];
for (const algorithm of algorithms) {
    for (const radius of radii) {
        const paired = new Map();
        for (const ep of episodes.filter(x => x.algorithm === algorithm && x.radius === radius)) {
            const key = `${ep.map}/${ep.query}`;
            const pair = paired.get(key) ?? {};
            assert(!pair[ep.graph], `Duplicate ${algorithm}/${radius}/${key}/${ep.graph}`);
            pair[ep.graph] = ep;
            paired.set(key, pair);
        }
        assert.equal(paired.size, 200);
        const pairs = [...paired.values()];
        assert(pairs.every(({lattice, mesh}) => lattice && mesh));
        const reached = pairs.filter(({lattice, mesh}) => lattice.status === 'reached' && mesh.status === 'reached');
        groups.push({algorithm, radius, reached});
    }
}

function quantile(values, p) {
    assert(values.length > 0);
    const sorted = [...values].sort((a, b) => a - b);
    const index = p * (sorted.length - 1);
    const lower = Math.floor(index);
    return sorted[lower] + (sorted[Math.ceil(index)] - sorted[lower]) * (index - lower);
}

const sum = (items, getter) => items.reduce((total, item) => total + getter(item), 0);
const xml = value => String(value).replace(/[&<>"']/g, c => ({'&':'&amp;', '<':'&lt;', '>':'&gt;', '"':'&quot;', "'":'&apos;'})[c]);
const times = value => `${value.toFixed(2)}×`;
const linear = (lo, hi, left, width) => value => left + width * (value - lo) / (hi - lo);
const text = (x, y, label, cls = '', anchor = 'start') =>
    `<text x="${x}" y="${y}" class="${cls}" text-anchor="${anchor}">${xml(label)}</text>`;
const line = (x1, y1, x2, y2, stroke = palette.grid, width = 1, extra = '') =>
    `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="${stroke}" stroke-width="${width}" ${extra}/>`;
const rect = (x, y, width, height, fill, extra = '') =>
    `<rect x="${x}" y="${y}" width="${width}" height="${height}" fill="${fill}" ${extra}/>`;
const dot = (x, y, fill, square = false) => square
    ? rect(x - 4.5, y - 4.5, 9, 9, fill, 'rx="1"')
    : `<circle cx="${x}" cy="${y}" r="5" fill="${fill}"/>`;

function save(name, title, subtitle, width, height, marks) {
    fs.mkdirSync(output, {recursive: true});
    const svg = [
        `<svg xmlns="http://www.w3.org/2000/svg" width="${width}" height="${height}" viewBox="0 0 ${width} ${height}" role="img" aria-labelledby="title desc">`,
        `<title id="title">${xml(title)}</title><desc id="desc">${xml(subtitle)}</desc>`,
        `<style>text{font-family:Inter,'Segoe UI',Arial,sans-serif;font-size:15px;fill:${palette.ink};font-variant-numeric:tabular-nums}` +
        `.title{font-size:29px;font-weight:650}.sub{font-size:15px;fill:${palette.muted}}.head{font-size:18px;font-weight:650}` +
        `.label{font-weight:600}.value{font-size:15px;font-weight:600}.tick{font-size:13px;fill:${palette.muted}}` +
        `.small{font-size:14px;fill:${palette.muted}}.cell{font-size:16px;font-weight:650}</style>`,
        rect(0, 0, width, height, '#ffffff'), text(28, 43, title, 'title'), text(29, 68, subtitle, 'sub'),
        ...marks, '</svg>', '',
    ].join('\n');
    fs.writeFileSync(path.join(output, `${name}.svg`), svg);
}

function pairedFigure(metric, name, title, subtitle, lo, hi, ticks, axisLabel) {
    const marks = [];
    const ratio = group => {
        const values = group.reached.filter(pair => pair.lattice[metric] > 0 && pair.mesh[metric] > 0)
            .map(pair => pair.mesh[metric] / pair.lattice[metric]);
        return [.25, .5, .75].map(p => quantile(values, p));
    };
    const positions = [166, 202];
    marks.push(dot(797, 97, palette.mesh), text(810, 102, 'Radius 20', 'small'),
        dot(926, 97, palette.radius50, true), text(939, 102, 'Radius 50', 'small'));
    algorithms.forEach((algorithm, col) => {
        const left = 36 + 369 * col;
        const width = 265;
        const x = linear(lo, hi, left, width);
        marks.push(text(left, 128, algorithm, 'head'), text(left + 303, 128, 'Median', 'tick', 'middle'));
        for (const tick of ticks) {
            const parity = tick === 1;
            marks.push(line(x(tick), 145, x(tick), 225, parity ? palette.neutral : palette.grid,
                parity ? 1.5 : 1, parity ? 'stroke-dasharray="5 4"' : ''),
                text(x(tick), 246, `${tick}×`, 'tick', 'middle'));
        }
        marks.push(line(left, 225, left + width, 225));
        for (const group of groups.filter(group => group.algorithm === algorithm)) {
            const y = positions[radii.indexOf(group.radius)];
            const [q1, m, q3] = ratio(group);
            assert(q1 >= lo && q3 <= hi, `${name}: chart range excludes an interquartile interval`);
            const color = group.radius === 20 ? palette.mesh : palette.radius50;
            marks.push(line(x(q1), y, x(q3), y, color, 3, 'stroke-linecap="round"'),
                dot(x(m), y, color, group.radius === 50), text(left + 303, y + 5, times(m), 'value', 'middle'));
        }
    });
    marks.push(text(570, 277, axisLabel, 'small', 'middle'));
    save(name, title, subtitle, 1140, 295, marks);
}

function timingTail() {
    const marks = [];
    const positions = [162, 208, 254, 300];
    const ticks = [.05, .2, 1, 5, 20, 100];
    const statistics = [
        ['Median', values => quantile(values, .5)], ['Mean', values => sum(values, x => x) / values.length],
        ['90th percentile', values => quantile(values, .9)], ['99th percentile', values => quantile(values, .99)],
    ];
    marks.push(dot(825, 96, palette.lattice, true), text(838, 101, 'Lattice', 'small'),
        dot(946, 96, palette.mesh), text(959, 101, 'Mesh', 'small'));
    statistics.forEach(([label], idx) => marks.push(text(29, positions[idx] + 5, label, 'small')));
    algorithms.forEach((algorithm, col) => {
        const left = 147 + col * 327;
        const width = 287;
        const log = linear(Math.log(ticks[0]), Math.log(ticks.at(-1)), left, width);
        const x = value => log(Math.log(value));
        marks.push(text(left, 127, algorithm, 'head'));
        for (const tick of ticks) {
            marks.push(line(x(tick), 143, x(tick), 319), text(x(tick), 342, `${tick}`, 'tick', 'middle'));
        }
        const pairs = groups.filter(group => group.algorithm === algorithm).flatMap(group => group.reached);
        const series = ['lattice', 'mesh'].map(graph => pairs.map(pair => pair[graph].time));
        statistics.forEach(([, statistic], idx) => {
            const [lattice, mesh] = series.map(statistic);
            assert(Math.min(lattice, mesh) >= ticks[0] && Math.max(lattice, mesh) <= ticks.at(-1));
            const y = positions[idx];
            marks.push(line(x(lattice), y - 4, x(mesh), y + 4, '#aebbc8', 1.5),
                dot(x(lattice), y - 4, palette.lattice, true), dot(x(mesh), y + 4, palette.mesh));
        });
    });
    marks.push(text(570, 379, 'Search and reconstruction per episode (seconds, log scale)', 'small', 'middle'));
    save('mesh-time-tail', 'Typical time and the cost of the slowest episodes',
        '1×1 robot. Only successful pairs are included. Maps and visibility radii are pooled.', 1140, 400, marks);
}

function timingBars(name, title, statistic, byMap) {
    const graphs = ['lattice', 'mesh'];
    const tickFormat = new Intl.NumberFormat('en-US');
    const valueFormat = new Intl.NumberFormat('en-US', {minimumFractionDigits: 1, maximumFractionDigits: 1});

    const panels = (byMap ? maps : [null]).map(map => {
        const rows = algorithms.map(algorithm => {
            const pairs = groups.filter(group => group.algorithm === algorithm)
                .flatMap(group => group.reached)
                .filter(pair => !byMap || pair.lattice.map === map);
            const values = pairs.length ? graphs.map(graph => statistic(pairs.map(pair => pair[graph].time * 1000))) : [];
            return {count: pairs.length, values};
        });
        const largest = Math.max(0, ...rows.flatMap(entry => entry.values));
        const paddedMax = Math.max(1, largest * 1.1);
        const approxStep = paddedMax / 4;
        const magnitude = 10 ** Math.floor(Math.log10(approxStep));
        const tickStep = [1, 2, 2.5, 3, 5, 10].map(factor => factor * magnitude).find(step => step >= approxStep);
        return {map, rows, tickStep, tickCount: Math.ceil(paddedMax / tickStep)};
    });

    const marks = [];
    const legendLeft = byMap ? 861 : 574;
    graphs.forEach((graph, index) => {
        const x = legendLeft + 115 * index;
        marks.push(rect(x, 90, 14, 11, palette[graph]), text(x + 21, 100, index === 0 ? 'Lattice' : 'Mesh', 'small'));
    });

    const barOffset = byMap ? 29 : 41;
    const barWidth = byMap ? 44 : 66;
    panels.forEach(({map, rows, tickStep, tickCount}, index) => {
        const left = 96 + 554 * (index % 2);
        const top = 153 + 320 * Math.floor(index / 2);
        const width = byMap ? 440 : 662;
        const bottom = top + 214;
        const height = linear(0, tickCount * tickStep, 0, bottom - top);
        const axisX = left - 66;
        const axisY = (top + bottom) / 2;

        marks.push(text(left + width / 2, top - 15, labels.get(map) ?? map ?? 'All maps', 'head', 'middle'),
            `<g transform="rotate(-90 ${axisX} ${axisY})">` +
            text(axisX, axisY, 'Search time (ms)', 'small', 'middle') + '</g>');
        for (let tick = 0; tick <= tickCount; tick++) {
            const value = tick * tickStep;
            const y = bottom - height(value);
            marks.push(line(left, y, left + width, y, tick === 0 ? palette.neutral : palette.grid),
                text(left - 9, y + 4, tickFormat.format(value), 'tick', 'end'));
        }
        rows.forEach(({count, values}, ai) => {
            const center = left + width * (ai + .5) / algorithms.length;
            marks.push(text(center, bottom + 24, algorithms[ai], 'label', 'middle'),
                text(center, bottom + 43, `n = ${count} pairs`, 'tick', 'middle'));
            values.forEach((value, gi) => {
                const x = center + (gi === 0 ? -barOffset : barOffset);
                const barHeight = height(value);
                const y = bottom - barHeight;
                marks.push(rect(x - barWidth / 2, y, barWidth, barHeight, palette[graphs[gi]]),
                    text(x, y - 7, valueFormat.format(value), 'tick', 'middle'));
            });
        });
    });
    const scope = byMap ? 'by-map' : 'all-maps';
    const subtitle = byMap
        ? 'Both graphs reached the goal in each pair. Visibility radii 20 and 50 are pooled.'
        : 'Both graphs reached the goal in each pair. All maps and both visibility radii are pooled.';
    save(`mesh-${name}-time-${scope}-1x1`, `${title} · 1×1 robot`,
        subtitle, byMap ? 1140 : 800, byMap ? 751 : 431, marks);
}

function workMatrices() {
    const marks = [];
    const rowHeight = 43;
    const metrics = [
        {label: 'Fewer collision checks', left: 214,
            value: pairs => 1 - sum(pairs, x => x.mesh.checks) / sum(pairs, x => x.lattice.checks),
            format: x => `${(100 * x).toFixed(1)}%`, fill: () => '#dcefe9'},
        {label: 'Replans  ·  Mesh / lattice', left: 677,
            value: pairs => sum(pairs, x => x.mesh.replans) / sum(pairs, x => x.lattice.replans),
            format: times, fill: x => x > 1 ? '#f6e5d6' : '#dcefe9'},
    ];
    metrics.forEach(metric => {
        marks.push(text(metric.left, 107, metric.label, 'head'));
        radii.forEach((radius, i) => {
            marks.push(text(metric.left + 98 + 208 * i, 137, `Radius ${radius}`, 'label', 'middle'));
        });
    });
    algorithms.forEach((algorithm, ai) => {
        const top = 153 + ai * rowHeight;
        marks.push(text(29, top + 23, algorithm, 'label'));
        radii.forEach((radius, ri) => {
            const {reached} = groups.find(x => x.algorithm === algorithm && x.radius === radius);
            metrics.forEach(metric => {
                const x = metric.left + 208 * ri;
                const value = metric.value(reached);
                marks.push(rect(x, top, 196, 34, metric.fill(value), 'rx="4"'),
                    text(x + 98, top + 23, metric.format(value), 'cell', 'middle'));
            });
        });
    });
    save('mesh-collision-checks-and-replans', 'Collision checks and replanning',
        '1×1 robot. Totals over successful pairs in each group. Visibility radius is in cells.', 1140, 294, marks);
}

pairedFigure('time', 'mesh-paired-time', 'Paired search time by planner',
    '1×1 robot. Dot shows the median and line shows the middle 50% of successful pairs.',
    .4, 1.1, [.4, .55, .7, .85, 1], 'Mesh / lattice search time  ·  below 1× favors Mesh');
pairedFigure('steps', 'mesh-paired-search-steps', 'Paired OPEN search steps by planner',
    '1×1 robot. Dot shows the median and line shows the middle 50% of successful pairs.',
    0, 16, [1, 4, 8, 12, 16], 'Mesh / lattice search steps  ·  above 1× means more steps for Mesh');
timingTail();
for (const byMap of [true, false]) {
    timingBars('mean', 'Mean search time', values => sum(values, x => x) / values.length, byMap);
    timingBars('median', 'Median search time', values => quantile(values, .5), byMap);
}
workMatrices();
