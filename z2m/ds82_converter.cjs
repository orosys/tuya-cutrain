const l = require('zigbee-herdsman-converters/lib/legacy');
const tuya = require('zigbee-herdsman-converters/lib/tuya');
const {presets:e,access:a} = require('zigbee-herdsman-converters/lib/exposes');
const id = '0x0000000000000000';   // <- IEEE address of YOUR device (converter is bound to one device on purpose)
if (!/^0x[0-9a-f]{16}$/i.test(id)) throw Error('Expected one DS82 IEEE address');
const matches = address => !/^0x0{16}$/i.test(id) && address?.toLowerCase() === id.toLowerCase();
const validRelease = ms => Number.isInteger(ms) && ms >= 0 && ms <= 200 && ms % 8 === 0;
const rx = l.fromZigbee.tuya_cover;
let queue = Promise.resolve();
module.exports = {
 fingerprint:[{modelID:'TS0601',manufacturerName:'_TZE200_zpzndjez',ieeeAddr:new RegExp('^'+id+'$','i'),priority:20}],
 model:'DS82-V51', vendor:'Tuya', description:'DS82 curtain drive (custom firmware v12.3.1)',
 exposes:[
  e.cover_position().setAccess('position',a.STATE_SET),
  e.binary('reverse_direction',a.STATE_SET,true,false).withCategory('config').withDescription('Reverse motor and encoder direction'),
  e.numeric('motor_speed',a.STATE_SET).withValueMin(0).withValueMax(255).withValueStep(1).withCategory('config').withDescription('Travel PWM limit, 0 = 30%, 255 = 100%'),
  e.numeric('clutch_release_ms',a.STATE_SET).withValueMin(0).withValueMax(200).withValueStep(8).withUnit('ms').withCategory('config')
   .withDescription('Maximum reverse pulse after arrival. One Hall count per 8 ms. 0 disables release. Set only when idle.')
 ],
 fromZigbee:[{...rx,convert(model,msg,publish,options,meta){
  if(!matches(meta.device?.ieeeAddr))return;
  const dpValues=msg.data.dpValues.filter(d=>d.dp!==106 && d.dp!==5);
  const data=rx.convert(model,{...msg,data:{...msg.data,dpValues}},publish,options,meta)||{};
  for(const d of msg.data.dpValues){
   if(d.dp===5 && d.datatype===4 && d.data.length===1 && d.data[0]<=1)data.reverse_direction=d.data[0]===1;
   if(d.dp===106 && d.datatype===2 && d.data?.length===4 && !(d.data[0]|d.data[1]|d.data[2]) && validRelease(d.data[3]))
    data.clutch_release_ms=d.data[3];
  }
  return data;
 }}],
 toZigbee:[l.toZigbee.tuya_cover_control,{
  key:['options','reverse_direction','motor_speed','clutch_release_ms'],
  async convertSet(entity,key,value,meta){
   if(!matches(meta.device?.ieeeAddr) || !matches(entity.getDevice?.()?.ieeeAddr))throw Error('DS82 address mismatch');
   const v=key==='options'?value:{[key]:value};
   let d=v.reverse_direction,s=v.motor_speed,ms=v.clutch_release_ms;
   if(d==='true'||d==='false')d=d==='true';
   if(typeof s==='string' && /^[0-9]{1,3}$/.test(s))s=Number(s);
   if(typeof ms==='string' && /^[0-9]{1,3}$/.test(ms))ms=Number(ms);
   if(d!==undefined && typeof d!=='boolean')throw Error('Expected boolean');
   if(s!==undefined && (!Number.isInteger(s)||s<0||s>255))throw Error('Expected speed 0-255');
   if(ms!==undefined && !validRelease(ms))throw Error('Expected clutch_release_ms 0-200 in steps of 8');
   // Publish only what the MCU echoes. A busy motor refuses a new release setting.
   // Keep all three settings on the same per-endpoint Tuya sequence counter.
   for(const [dp,val] of [[5,d],[105,s],[106,ms]]){
    if(val===undefined)continue;
    const task=queue.then(()=>dp===5 ? tuya.sendDataPointEnum(entity,5,Number(val)) :
     tuya.sendDataPointValue(entity,dp,val));
    queue=task.catch(()=>{}).then(()=>new Promise(r=>setTimeout(r,600)));
    await task;
   }
  }
 }]
};
