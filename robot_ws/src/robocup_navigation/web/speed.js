"use strict";
(function(root,factory){const api=factory();if(typeof module==="object"&&module.exports)module.exports=api;else root.RoboCupSpeed=api;})(typeof globalThis!=="undefined"?globalThis:this,()=>{
  const hard={linear:0.40,angular:0.80};
  const presets={fine:{linear:0.10,angular:0.30},normal:{linear:0.20,angular:0.50},fast:{linear:0.40,angular:0.80}};
  // Unit vectors per direction; diagonals combine forward/back with a turn,
  // matching the vendor nine-key block.
  const vectors={
    forward:{x:1,yaw:0},backward:{x:-1,yaw:0},
    left:{x:0,yaw:1},right:{x:0,yaw:-1},
    forward_left:{x:1,yaw:1},forward_right:{x:1,yaw:-1},
    backward_left:{x:-1,yaw:1},backward_right:{x:-1,yaw:-1},
  };
  const valid=value=>typeof value==="number"&&Number.isFinite(value)&&value>0;
  class SpeedSettings {
    constructor(stop){this.stop=stop;this.linear=0.20;this.angular=0.50;this.caps={...hard};this.available=false;this.reason="等待速度守护就绪";this.legacy=false;}
    bounded(axis,value,caps=this.caps){return Math.min(caps[axis],Math.max(Math.min(axis==="linear"?0.05:0.10,caps[axis]),value));}
    sync(profile){
      const limits=profile?.limits;
      const available=profile?.available===true&&valid(limits?.x)&&valid(limits?.yaw);
      const caps=available?{linear:Math.min(hard.linear,limits.x),angular:Math.min(hard.angular,limits.yaw)}:{...hard};
      const linear=this.bounded("linear",this.linear,caps),angular=this.bounded("angular",this.angular,caps);
      if((this.available&&!available)||linear!==this.linear||angular!==this.angular)this.stop();
      this.available=available;this.caps=caps;this.linear=linear;this.angular=angular;
      this.legacy=available&&profile.legacy_guard===true;this.reason=profile?.reason||"等待速度守护就绪";
    }
    choose(values){
      const next={linear:this.linear,angular:this.angular};
      for(const [axis,raw] of Object.entries(values)){
        if(!Object.prototype.hasOwnProperty.call(hard,axis)||typeof raw!=="number"||!Number.isFinite(raw))throw new Error("无效的调速值");
        next[axis]=this.bounded(axis,raw);
      }
      // Revoke the old hold/lease before applying a new speed.
      this.stop();this.linear=next.linear;this.angular=next.angular;
    }
    preset(name){if(!Object.prototype.hasOwnProperty.call(presets,name))throw new Error("未知速度档位");this.choose(presets[name]);}
    velocity(direction){
      if(!this.available)throw new Error("速度守护尚未就绪");
      const unit=Object.prototype.hasOwnProperty.call(vectors,direction)?vectors[direction]:null;
      if(!unit)throw new Error("未知遥控方向");
      return {x:unit.x*this.linear,y:0,yaw:unit.yaw*this.angular};
    }
  }
  return {SpeedSettings,presets,vectors};
});
