const l = require('zigbee-herdsman-converters/lib/legacy');
const {presets:e,access:a} = require('zigbee-herdsman-converters/lib/exposes');
const id = '0x0000000000000000';   // <- IEEE address of YOUR device (converter is bound to one device on purpose)
const rx = l.fromZigbee.tuya_cover;
const opt = l.toZigbee.tuya_cover_options;
let queue = Promise.resolve();
module.exports = {
 fingerprint:[{modelID:'TS0601',manufacturerName:'_TZE200_zpzndjez',ieeeAddr:new RegExp('^'+id+'$','i'),priority:20}],
 model:'DS82-V51', vendor:'Tuya', description:'DS82 USB test board',
 exposes:[
  e.cover_position().setAccess('position',a.STATE_SET),
  e.binary('reverse_direction',a.STATE_SET,true,false).withCategory('config').withDescription('Reverse motor and encoder direction'),
  e.numeric('motor_speed',a.STATE_SET).withValueMin(0).withValueMax(255).withValueStep(1).withCategory('config').withDescription('Speed setting, 0 disables motion')
 ],
 fromZigbee:[{...rx,convert(model,msg,publish,options,meta){
  if(meta.device.ieeeAddr!==id)return;
  const data=rx.convert(model,msg,publish,options,meta)||{};
  for(const d of msg.data.dpValues){
   if(d.dp===5 && d.datatype===4 && d.data.length===1 && d.data[0]<=1)data.reverse_direction=d.data[0]===1;
  }
  return data;
 }}],
 toZigbee:[l.toZigbee.tuya_cover_control,{
  key:['options','reverse_direction','motor_speed'],
  async convertSet(entity,key,value,meta){
   if(meta.device?.ieeeAddr!==id || entity.getDevice?.().ieeeAddr!==id)throw Error('DS82 address mismatch');
   const v=key==='options'?value:{[key]:value};
   let d=v.reverse_direction,s=v.motor_speed;
   if(d==='true'||d==='false')d=d==='true';
   if(typeof s==='string' && /^[0-9]{1,3}$/.test(s))s=Number(s);
   if(d!==undefined && typeof d!=='boolean')throw Error('Expected boolean');
   if(s!==undefined && (!Number.isInteger(s)||s<0||s>255))throw Error('Expected speed 0-255');
   for(const part of [d===undefined?null:{reverse_direction:d},s===undefined?null:{motor_speed:s}]){
    if(!part)continue;
    const task=queue.then(()=>opt.convertSet(entity,'options',part,meta));
    queue=task.catch(()=>{}).then(()=>new Promise(r=>setTimeout(r,600)));
    await task;
   }
  }
 }]
};
