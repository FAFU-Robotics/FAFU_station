"use strict";

const assert = require("assert");
const path = require("path");

const { create, shouldDrop, createStopDelivery } = require(
  path.join(__dirname, "..", "..", "robot_station", "web", "static", "js", "cmdqueue.js")
);

function test(name, fn) {
  try {
    fn();
    console.log("ok - " + name);
  } catch (err) {
    console.error("not ok - " + name);
    console.error(err && err.stack ? err.stack : err);
    process.exitCode = 1;
  }
}

test("断线期间拒绝离散指令、跟随指令及旧会话中的普通操作",()=>{
  const queue=create();
  for(const t of ["arm","home","cart","cart_go","teach","power","mode","clear","grip","path","workbench",
      "release","touch","park","rtt","script","replay","link","rec_stop","rec_start","unknown",undefined]){
    for(const stream of [true,false]){
      const command={t,stream,action:"run",session:"old"};
      assert.ok(shouldDrop(command));
      assert.strictEqual(queue.enqueue(command),false);
    }
  }
  let count=0;
  assert.ok(queue.flush(()=>{count++;return true;}));
  assert.strictEqual(count,0);
});
test("急停合并且不附带旧会话，错误或发送失败仍可重试",()=>{
  const queue=create(),message={t:"e",session:"old",action:"resume"};
  assert.ok(queue.enqueue(message));message.t="clear";
  assert.strictEqual(queue.enqueue({t:"e"}),false);
  assert.strictEqual(queue.enqueue({t:"home"}),false);
  assert.strictEqual(queue.size(),1);
  assert.strictEqual(queue.flush(()=>{throw new Error("closed");}),false);
  assert.strictEqual(queue.flush(()=>false),false);
  const sent=[];
  assert.ok(queue.flush(obj=>{sent.push(obj);return true;}));
  assert.ok(queue.flush(obj=>{sent.push(obj);return true;}));
  assert.deepStrictEqual(sent,[{t:"e"}]);
  assert.strictEqual(queue.size(),0);
});
test("锁存已回读后无须重复发送",()=>{
  const queue=create();
  queue.enqueue({t:"e"});
  queue.confirmed();
  assert.strictEqual(queue.size(),0);
});

// 手动推进时钟，独立验证无应答、显式拒绝、重连和帧乱序。
function stopFixture(){
  const sent=[],timers=new Map(),routes=[];
  let at=5000,id=0;
  function route(label){
    return {readyState:1,send(raw){sent.push([label,JSON.parse(raw)]);}};
  }
  const delivery=createStopDelivery(()=>routes,{
    now:()=>at,
    setTimer(fn,ms){timers.set(++id,{fn,ms});return id;},
    cancelTimer(id){timers.delete(id);},
  });
  function advance(ms){
    assert.strictEqual(timers.size,1);
    const [i,item]=timers.entries().next().value;
    assert.strictEqual(item.ms,ms);
    timers.delete(i);at+=ms;item.fn();
  }
  return {delivery,sent,timers,routes,route,advance};
}
test("两条通道静默时各发一次。重连只补发尚未锁存的请求",()=>{
  const {delivery,sent,timers,routes,route,advance}=stopFixture();
  routes.push(route("stop"),route("cmd"));
  assert.ok(delivery.send("a"));
  advance(1200);
  delivery.closed(routes[0]);
  advance(1200);
  assert.strictEqual(timers.size,0);
  assert.deepStrictEqual(sent,[["stop",{t:"e"}],["cmd",{t:"e"}]]);
  routes[1]=route("new");delivery.flush();
  assert.strictEqual(sent.length,3);
  delivery.observe({safety:"ESTOP_LATCHED",connection:{session:"b"},sample_time:7.401},0);
  assert.strictEqual(timers.size,0);
  assert.strictEqual(delivery.pending(),false);
  delivery.closed(routes[1]);routes[1]=route("unused");delivery.flush();
  assert.strictEqual(sent.length,3);
});
test("握手前、发送前、原会话和过期的锁存均不确认。受理只能取消无应答计时",()=>{
  const {delivery,sent,timers,routes,route}=stopFixture();
  const latch=(session,sample_time)=>({safety:"ESTOP_LATCHED",connection:{session},sample_time});
  assert.strictEqual(delivery.send("a"),false);
  delivery.observe(latch("b",5.01),0);
  assert.ok(delivery.pending());
  routes.push(route("stop"),route("cmd"));
  delivery.flush();
  delivery.reply(routes[0],{t:"ack",op:"e",ok:true});
  assert.strictEqual(timers.size,0);
  for(const [session,t,age] of [["b",4.999,1],["b",5,0],["a",5.1,0],["b",5.1,1000],["",5.2,0],["b",NaN,0]]){
    delivery.observe(latch(session,t),age);
    assert.ok(delivery.pending());
  }
  delivery.observe({...latch("b",5.2),safety:"OPERATING"},0);
  assert.ok(delivery.pending());
  delivery.observe(latch("b",5.2),0);
  assert.strictEqual(delivery.pending(),false);
  assert.deepStrictEqual(sent,[["stop",{t:"e"}]]);
});
test("抛错不丢请求。拒绝只能触发尚未发送过的备用连接",()=>{
  const {delivery,sent,timers,routes,route,advance}=stopFixture();
  routes.push({readyState:1,send(){throw new Error("closed");}});
  assert.strictEqual(delivery.send("a"),false);
  routes[0]=route("stop");routes.push(route("cmd"));
  advance(250);
  const rejected={t:"ack",op:"e",ok:false};
  delivery.reply(routes[1],rejected);
  assert.strictEqual(sent.length,1);
  for(const socket of [...routes,...routes])delivery.reply(socket,rejected);
  assert.deepStrictEqual(sent,[["stop",{t:"e"}],["cmd",{t:"e"}]]);
  assert.strictEqual(timers.size,0);
  assert.ok(delivery.pending());
  assert.ok(delivery.send("b"));
  assert.strictEqual(sent.length,3);
});
test("同一连接上的前一次受理迟到，不能取消后一次急停的补发",()=>{
  const {delivery,sent,routes,route,advance}=stopFixture();
  routes.push(route("stop"),route("cmd"));
  assert.ok(delivery.send("a"));
  assert.ok(delivery.send("a"));
  assert.strictEqual(delivery.reply(routes[0],{t:"ack",op:"e",ok:true}),false);
  advance(1200);
  assert.deepStrictEqual(sent,[["stop",{t:"e"}],["stop",{t:"e"}],["cmd",{t:"e"}]]);
  assert.ok(delivery.pending());
});
