// Exercise the simulation overlay confirmation logic without a real robot.
const assert = require('node:assert/strict');
const vm = require('node:vm');
const fs = require('node:fs');
const source = fs.readFileSync(process.argv[2], 'utf8');
const start = source.indexOf('function cancelConfirmation()');
const end = source.indexOf('function sendCommand(command)', start);
assert(start >= 0 && end > start);
function element() {
    return {style: {}, children: [], removed: false,
        append(...children) { this.children.push(...children); },
        remove() {this.removed = true;}};
}
let time = 2000, sent = [], messages = [];
const context = {
    confirmationPanel: null, authenticated: true, simulationOperator: true, ownsControl: true,
    ws: {readyState: 1, close() {}}, WebSocket: {OPEN: 1, CLOSING: 2}, stopLocalControl() {},
    latestTelemetry: {map_id: 'map1'}, mapData: {map_id: 'map1'}, lastTelemetryAt: 2000,
    geofenceSignature: 'boundary1', disconnectReason: '',
    performance: {now: () => time},
    document: {createElement: element, body: {prepend() {}}},
    showCommandStatus: msg => messages.push(msg),
    sendCommand: cmd => sent.push(cmd),
    setTimeout: () => {}
};
vm.createContext(context);
vm.runInContext(source.slice(start, end), context);
function openConfirmation() {
    context.requestConfirmation('Approve map?', {action: 'confirm_map_policy'});
    return context.confirmationPanel;
}
let panel = openConfirmation();
assert(panel && sent.length === 0);
panel.children[1].onclick();
assert.equal(sent.length, 1);
assert.equal(sent[0].action, 'confirm_map_policy');
assert.equal(context.confirmationPanel, null);
panel = openConfirmation();
context.latestTelemetry = {map_id: 'map2'};
panel.children[1].onclick();
assert.equal(sent.length, 1);
context.latestTelemetry = {map_id: 'map1'};
panel = openConfirmation();
context.geofenceSignature = 'boundary2';
panel.children[1].onclick();
assert.equal(sent.length, 1);
panel = openConfirmation();
context.closeSession('lost');
panel.children[1].onclick();
assert.equal(sent.length, 1);
context.mapData = null;
assert.equal(openConfirmation(), null);
context.mapData = {map_id: 'map1'};
time += 1001;
assert.equal(openConfirmation(), null);
assert.match(messages.at(-1), /Telemetry stale/);
console.log('Simulation confirmation regressions passed');
