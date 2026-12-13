/* 断开连接只保留一项软件急停请求。普通操作须在新会话中由操作者再次发起。 */
((root,factory)=>{
  const result=factory();
  if(typeof module==="object" && module.exports)module.exports=result;
  else root.CmdQueue=result;
})(globalThis,()=>{
  "use strict";
  const shouldDrop=message=>message?.t!=="e";
  function create(){
    let pending=false;
    function enqueue(message){
      if(shouldDrop(message)||pending)return false;
      pending=true;
      return true;
    }
    function flush(send){
      if(!pending)return true;
      // 只发送固定请求，丢弃旧会话及附加参数。发送失败保留下一次重试。
      try{if(send({t:"e"})!==true)return false;}
      catch{return false;}
      pending=false;
      return true;
    }
    return {enqueue,flush,size:()=>pending?1:0,confirmed:()=>{pending=false;}};
  }

  // 一次点击对应一个待核实的请求。只有急停可以跨连接保留，每个可写连接最多成功发送一次。
  function createStopDelivery(routes, {now=Date.now, setTimer=setTimeout, cancelTimer=clearTimeout}={}) {
    const queue=create();
    // 两个通道均逐个处理急停，固定的请求没有编号。按连接计数，旧回执不能撤销新点击的补发。
    const outstanding=new WeakMap();
    let request=null, timer=null;
    function cancelRetry(){
      if(timer!==null)cancelTimer(timer);
      timer=null;
    }
    function retryAfter(ms,handler){
      cancelRetry();
      const active=request;
      timer=setTimer(()=>{
        timer=null;
        if(request===active)handler();
      },ms);
    }
    function flush(){
      if(!request || !queue.size())return;
      const active=request;
      let failed=false;
      queue.flush(message=>{
        for(const socket of routes()){
          if(socket?.readyState!==1 || active.sent.has(socket))continue;
          const at=now();
          try{socket.send(JSON.stringify(message));}
          catch{failed=true;continue;}
          active.sent.add(socket);
          outstanding.set(socket,(outstanding.get(socket) || 0)+1);
          active.last=socket;
          active.sentAt??=at;
          // 连接保持打开也可能没有应答。切换到尚未尝试的通道，不在两个通道间循环重发。
          retryAfter(1200,()=>retry(socket));
          return true;
        }
        return false;
      });
      if(failed && queue.size())retryAfter(250,flush);
    }
    function retry(socket){
      if(!socket || request?.last!==socket)return;
      cancelRetry();
      request.last=null;
      queue.enqueue({t:"e"});
      flush();
    }
    function send(session){
      cancelRetry();
      request={session,sent:new WeakSet(),last:null,sentAt:null};
      queue.enqueue({t:"e"});
      flush();
      return request.sentAt!==null;
    }
    function reply(socket,ack){
      const count=outstanding.get(socket);
      if(!count || ack?.t!=="ack" || ack.op!=="e" || typeof ack.ok!=="boolean")return false;
      outstanding.set(socket,count-1);
      if(count>1 || request?.last!==socket)return false;
      if(ack.ok)cancelRetry();
      else retry(socket);
      return true;
    }
    function observe(data,delay){
      // 运动服务每次锁存都会更新会话。回执、旧会话持续上报与发送前积压的帧不能替代本次锁存。
      const session=data?.connection?.session;
      if(request?.sentAt==null || !session || session===request.session ||
          data.safety!=="ESTOP_LATCHED" || !Number.isFinite(data.sample_time) ||
          !(data.sample_time*1000>request.sentAt) || !Number.isFinite(delay) || delay<0 || delay>=1000)return;
      cancelRetry();
      request=null;
      queue.confirmed();
    }
    return {send,flush,closed:retry,reply,observe,pending:()=>request!==null};
  }
  return {create,shouldDrop,createStopDelivery};
});
