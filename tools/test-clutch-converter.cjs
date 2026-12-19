// Offline only. Real zigbee-herdsman-converters, no coordinator or MQTT connection.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const file = require.resolve('../z2m/ds82_converter.cjs');
const template = fs.readFileSync(file, 'utf8');
const ieee = '0x00000000000000ab'; // artificial, for this test only
const device = {ieeeAddr: ieee, manufacturerName: '_TZE200_zpzndjez'};
const meta = {device, options: {}};
const sent = [];
class Endpoint {
    constructor() { this.deviceIeeeAddress = ieee; this.ID = 1; }
    getDevice() { return device; }
    async command(cluster, cmd, data) {
        assert.equal(cluster, 'manuSpecificTuya');
        assert.equal(cmd, 'dataRequest');
        assert.equal(data.dpValues.length, 1);
        sent.push({seq:data.seq, ...data.dpValues[0]});
    }
}
const endpoint = new Endpoint();
const delays = [];
const env = {module: {}, require, setTimeout(fn, ms) { delays.push(ms); fn(); }};
vm.runInNewContext(template.replace('0x0000000000000000', ieee.toUpperCase()), env, {filename:file});
const definition = env.module.exports;
const rx = definition.fromZigbee[0];
const tz = definition.toZigbee.find(c=>c.key.includes('clutch_release_ms'));
const send = (ms, target=endpoint, info=meta) => tz.convertSet(target, 'clutch_release_ms', ms, info);
const receive = (dpValues, info=meta) => rx.convert(definition, {endpoint, data:{dpValues}}, ()=>{}, {}, info);
const dp = (id,type,...bytes) => ({dp:id, datatype:type, data:Buffer.from(bytes)});
const value = ms => dp(106,2,0,0,0,ms);
const check = (point,id,type,bytes) => {
    assert.equal(point.dp, id);
    assert.equal(point.datatype, type);
    assert.deepEqual([...point.data], bytes);
};

async function test() {
    const feature = definition.exposes.find(e=>e.name==='clutch_release_ms');
    assert.equal(feature.unit, 'ms');
    assert.equal(feature.category, 'config');
    assert.deepEqual([feature.value_min,feature.value_max,feature.value_step,feature.access], [0,200,8,3]);
    assert(definition.fingerprint[0].ieeeAddr.test(ieee));
    assert(!definition.fingerprint[0].ieeeAddr.test('0x00000000000000ac'));
    for (let ms=0;ms<=200;ms+=8) {
        assert.equal(await send(ms), undefined); // no optimistic state
        check(sent.at(-1),106,2,[0,0,0,ms]);
        assert.equal(receive([value(ms)]).clutch_release_ms,ms);
    }
    await send('200');
    check(sent.at(-1),106,2,[0,0,0,200]);
    assert.equal(receive([value(64)]).clutch_release_ms,64); // busy MCU kept its setting
    console.log('PASS 26 release limits through 200 ms, echo-only state, milliseconds and configuration metadata');
    const before = sent.length;
    for (const v of [-1,1,7,95,97,100,201,208,256,1.5,true,null,'','1e1','80 ms',NaN,Infinity])
        await assert.rejects(send(v), /clutch_release_ms/);
    for (const malformed of [dp(106,4,80),dp(106,2,80),dp(106,2,0,0,1,80),value(7),value(208)])
        assert.equal(receive([malformed]).clutch_release_ms, undefined);
    await assert.rejects(send(80, {}), /address mismatch/);
    const other = {device:{...device,ieeeAddr:'0x00000000000000ac'}};
    await assert.rejects(send(80, endpoint, other), /address mismatch/);
    assert.equal(receive([value(80)],other),undefined);
    const raw = require(file);
    await assert.rejects(raw.toZigbee[1].convertSet(endpoint,'clutch_release_ms',80,meta), /address mismatch/);
    await assert.rejects(tz.convertSet(endpoint,'options',{motor_speed:80,clutch_release_ms:99},meta),/clutch_release_ms/);
    assert.equal(sent.length,before);
    console.log('PASS invalid writes/reports, mismatched endpoints, group and placeholder rejected');
    await tz.convertSet(endpoint,'options',{reverse_direction:true,motor_speed:81,clutch_release_ms:80},meta);
    check(sent[before],5,4,[1]);
    check(sent[before+1],105,2,[0,0,0,81]);
    check(sent[before+2],106,2,[0,0,0,80]);
    assert.equal(new Set(sent.map(p=>p.seq)).size,sent.length);
    assert(delays.length>=sent.length-1 && delays.every(ms=>ms===600));
    const report = receive([dp(1,4,1),dp(3,2,0,0,0,75),dp(5,4,1),dp(105,2,0,0,0,81),value(80)]);
    assert.deepEqual([report.position,report.reverse_direction,report.motor_speed,report.clutch_release_ms],[75,true,81,80]);
    console.log('PASS direction, speed and release configuration queued separately, mixed position report intact');
}
test().catch(error=>{ console.error(error); process.exitCode=1; });
