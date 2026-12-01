"use strict";
(function(root,factory){const api=factory();if(typeof module==="object"&&module.exports)module.exports=api;else root.RoboCupKeyboard=api;})(typeof globalThis!=="undefined"?globalThis:this,()=>{
 // WASD/方向键是简写；九宫格 u i o / j k l / m , . 与厂家 wheeltec_keyboard 一致。
 const directions={
  KeyW:"forward",ArrowUp:"forward",
  KeyS:"backward",ArrowDown:"backward",
  KeyA:"left",ArrowLeft:"left",
  KeyD:"right",ArrowRight:"right",
  KeyI:"forward",KeyJ:"left",KeyL:"right",KeyU:"forward_left",
  KeyO:"forward_right",KeyM:"backward_right",Comma:"backward",Period:"backward_left",
 };
 function keyCode(e){if(e.code)return e.code;const k=e.key||"";if(k===" "||k==="Spacebar")return "Space";if(k===",")return "Comma";if(k===".")return "Period";return /^[a-z]$/i.test(k)?"Key"+k.toUpperCase():k;}
 function isEditableEvent(e){const path=typeof e.composedPath==="function"?e.composedPath():[e.target];return path.some(n=>n&&(n.isContentEditable||/^(INPUT|TEXTAREA|SELECT)$/i.test(n.tagName||"")||(typeof n.closest==="function"&&n.closest('input,textarea,select,[contenteditable]:not([contenteditable="false"]),[role="textbox"],[role="combobox"]'))));}
 class KeyboardController{
 constructor(options){this.options=options;this.armed=false;this.active=null;this.down=new Set();}
 changed(){this.options.onChange?.(this);}
 arm(){if(!this.options.canDrive())return false;this.down.clear();this.active=null;this.armed=true;this.changed();return true;}
 disarm(reason="键盘遥控已关闭"){this.armed=false;this.active=null;this.down.clear();this.options.onStop(reason);this.changed();}
 // Momentary stop for the nine-key block: release the throttle, stay armed.
 stop(reason="已按下停止键"){this.active=null;this.down.clear();this.options.onStop(reason);this.changed();}
 sync(){if(this.armed&&!this.options.canDrive())this.disarm("运动条件改变，请重新启用键盘遥控");}
 keydown(e){
  if(e.isComposing||e.keyCode===229||isEditableEvent(e)||e.ctrlKey||e.altKey||e.metaKey||e.shiftKey){if(this.armed)this.disarm("输入文字或快捷键时关闭键盘遥控");return false;}
  const code=keyCode(e);
  if(code==="Space"){e.preventDefault();if(!e.repeat){this.disarm("已发送停止请求");this.options.onEmergencyStop();}return true;}
  if(code==="KeyK"){if(!this.armed)return false;e.preventDefault();if(!e.repeat)this.stop();return true;}
  if(!directions[code]||!this.armed)return false;
  e.preventDefault();
  if(!this.options.canDrive()){this.disarm("运动条件未就绪");return true;}
  if(e.repeat||this.down.has(code))return true;
  this.down.add(code);if(this.active)return true;
  this.active=code;this.options.onDrive(directions[code],e);this.changed();return true;
 }
 keyup(e){const code=keyCode(e);this.down.delete(code);if(code!==this.active)return false;e.preventDefault();this.active=null;this.options.onStop("已松开方向键");this.changed();return true;}
 }
 return {KeyboardController,isEditableEvent,keyCode,directions};
});
