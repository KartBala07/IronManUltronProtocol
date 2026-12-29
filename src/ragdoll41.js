// Active ragdoll for street opponents. Fifteen particles carry the momentum
// of a hit. Springs toward the animated pose act as muscle tone: strong in a
// fighter who will recover, fading in one who will not.
//
// Street rigs are written bone by bone. Any other skeleton sets `rig.base`,
// the node carrying both pelvis and chest, and receives the difference
// between the simulated and the animated pose instead. That needs no
// particular bone axes. Side 0 is the one on the right of a rig seen from
// the front. Such a rig calls release() before its clips run each frame.
import {Box3,Matrix4,Quaternion,Vector3} from 'three'

const {abs,ceil,exp,max,min,sqrt}=Math
const smooth=(x,a,b)=>{x=min(1,max(0,(x-a)/(b-a)));return x*x*(3-2*x)}
const GRAVITY=24.65,UP=new Vector3(0,1,0)
// Waist, neck, crown, then shoulder, elbow, hand, hip, knee, ankle per side.
const WAIST=0,NECK=1,CROWN=2
const side=i=>({S:3+i*6,E:4+i*6,F:5+i*6,H:6+i*6,K:7+i*6,A:8+i*6})
const L=side(0),R=side(1),COUNT=15
const radius=[.15,.12,.12,.12,.07,.07,.12,.085,.075,.12,.07,.07,.12,.085,.075]
const mass=[3,2.4,1.4,2,1,.7,2.6,1.6,1,2,1,.7,2.6,1.6,1]
const MASS=mass.reduce((a,b)=>a+b)
const rigid=[[WAIST,L.H],[WAIST,R.H],[L.H,R.H],
  [WAIST,NECK],[WAIST,L.S],[WAIST,R.S],[L.S,R.S],[NECK,L.S],[NECK,R.S],[NECK,CROWN],
  [L.S,L.E],[L.E,L.F],[R.S,R.E],[R.E,R.F],[L.H,L.K],[L.K,L.A],[R.H,R.K],[R.K,R.A]]
// Minimum separations stand in for joint limits and self collision.
const apart=[[CROWN,WAIST,.64],[CROWN,L.S,.2],[CROWN,R.S,.2],[L.S,L.F,.2],[R.S,R.F,.2],
  [L.H,L.A,.3],[R.H,R.A,.3],[L.K,R.K,.17],[L.A,R.A,.16],[NECK,L.H,.56],[NECK,R.H,.56],
  [L.F,WAIST,.23],[R.F,WAIST,.23],[L.E,WAIST,.25],[R.E,WAIST,.25],[NECK,L.K,.4],[NECK,R.K,.4]]

export function makeRagdoll(rig){
  const {root,body,chest,head,arms,legs,scale,base,frame,girth=1}=rig,hips=base??rig.hips
  const crown=rig.crown??new Vector3(0,.19,0)
  const bones=[hips,chest,head,...arms.flatMap(a=>[a.arm,a.elbow]),...legs.flatMap(a=>[a.thigh,a.calf])]
  const make=()=>Array.from({length:COUNT},()=>new Vector3())
  const pos=make(),vel=make(),last=make(),pose=make()
  const rest=new Float32Array(rigid.length)
  const final=bones.map(()=>new Quaternion()),seat=new Vector3()
  const a=new Vector3(),b=new Vector3(),c=new Vector3(),m=new Matrix4()
  const turn=new Quaternion(),frameAt=new Vector3()
  const bounds=new Box3(),drift=new Vector3(),travel=new Vector3(),anchorAt=new Vector3()
  const pelvisQ=new Quaternion(),chestQ=new Quaternion(),poseQ=new Quaternion()
  const worldQ=new Quaternion(),baseQ=new Quaternion(),swing=new Quaternion(),inverse=new Quaternion()
  let on=false,settled=0,lift=0,rise=0,check=0,age=0,length=1,dead=false,frozen=false

  // Sample the pose the clips just produced. World matrices are current.
  function sample(){
    root.updateMatrixWorld(true)
    pose[WAIST].setFromMatrixPosition(chest.matrixWorld)
    pose[NECK].setFromMatrixPosition(head.matrixWorld)
    pose[CROWN].copy(crown).applyMatrix4(head.matrixWorld)
    for(const [i,n] of [L,R].entries()){
      const {arm,elbow,fist}=arms[i],{thigh,calf,foot}=legs[i]
      for(const [slot,bone] of [[n.S,arm],[n.E,elbow],[n.F,fist],[n.H,thigh],[n.K,calf],[n.A,foot]])
        pose[slot].setFromMatrixPosition(bone.matrixWorld)
    }
  }
  function basis(p,left,right,low,high,out){
    a.subVectors(p[right],p[left]).normalize()
    b.copy(high).sub(low).normalize()
    c.crossVectors(a,b).normalize()
    b.crossVectors(c,a)
    return out.setFromRotationMatrix(m.makeBasis(a,b,c))
  }
  const middle=new Vector3()
  const pelvis=(p,out)=>basis(p,L.H,R.H,middle.addVectors(p[L.H],p[R.H]).multiplyScalar(.5),p[WAIST],out)
  const thorax=(p,out)=>basis(p,L.S,R.S,p[WAIST],p[NECK],out)

  function start({velocity,push,power=5,point,duration=.6,fatal=false,yaw=0}){
    turn.setFromAxisAngle(UP,yaw)
    // A second hit keeps the current particles and adds its own momentum.
    if(!on){
      sample()
      for(let i=0;i<COUNT;i++){pos[i].copy(pose[i]);vel[i].copy(velocity)}
      for(const [i,[p,q]] of rigid.entries())rest[i]=pose[p].distanceTo(pose[q])
    }else if(frozen)return
    if(!on){
      lift=rise=check=settled=0;anchorAt.setFromMatrixPosition(root.matrixWorld)
      if(frame)frameAt.copy(frame.getWorldPosition(a))
    }
    on=true;age=0;length=duration;dead=fatal;frozen=false
    for(let i=0;i<COUNT;i++){
      // The struck part leaves first. Links drag the rest behind it.
      const near=point?exp(-pos[i].distanceToSquared(point)/(.13*scale*scale)):(i<=CROWN?.6:.15)
      vel[i].addScaledVector(push,power*near)
    }
  }
  function solve(floor){
    for(const [i,[p,q]] of rigid.entries()){
      a.subVectors(pos[q],pos[p])
      const d=a.length()||1e-5,f=(d-rest[i])/d/(1/mass[p]+1/mass[q])
      pos[p].addScaledVector(a,f/mass[p]);pos[q].addScaledVector(a,-f/mass[q])
    }
    for(const [p,q,gap] of apart){
      a.subVectors(pos[q],pos[p])
      const d=a.length()||1e-5,need=gap*scale
      if(d>=need)continue
      const f=(d-need)/d/(1/mass[p]+1/mass[q])*.6
      pos[p].addScaledVector(a,f/mass[p]);pos[q].addScaledVector(a,-f/mass[q])
    }
    // Knees fold back and elbows fold forward, relative to the torso.
    c.set(0,0,1).applyQuaternion(pelvisQ);hinge(L.H,L.K,L.A,1);hinge(R.H,R.K,R.A,1)
    c.set(0,0,1).applyQuaternion(chestQ);hinge(L.S,L.E,L.F,-1);hinge(R.S,R.E,R.F,-1)
    for(let i=0;i<COUNT;i++)pos[i].y=max(pos[i].y,floor+radius[i]*scale*girth)
  }
  function hinge(top,mid,end,sign){
    b.addVectors(pos[top],pos[end]).multiplyScalar(.5).sub(pos[mid])
    const wrong=b.dot(c)*sign
    if(wrong<=0)return
    pos[mid].addScaledVector(c,sign*wrong*.5)
    pos[top].addScaledVector(c,-sign*wrong*.2);pos[end].addScaledVector(c,-sign*wrong*.3)
  }
  function step(h,floor){
    const recover=dead?0:smooth(age,length*.3,length*.9)
    const tone=dead?22+300*(1-smooth(age,.04,.5)):170+520*recover
    const steer=70*(1-smooth(settled,.12,.6))
    const anchor=dead?700:330+500*recover
    thorax(pos,chestQ);pelvis(pos,pelvisQ)
    thorax(pose,poseQ)
    swing.copy(poseQ).invert().premultiply(chestQ)
    drift.setScalar(0)
    for(let i=0;i<COUNT;i++){
      const v=vel[i]
      v.y-=GRAVITY*h
      // Muscles work against the torso, so tone survives a tumble. Only a
      // fighter still on their feet is also held up in the world.
      if(i!==WAIST){
        a.subVectors(pose[i],pose[WAIST]).applyQuaternion(swing).add(pos[WAIST]).sub(pos[i])
        v.addScaledVector(a,tone*h);drift.addScaledVector(a,tone*h*mass[i])
      }
      const trunk=i<=NECK||i===L.S||i===R.S||i===L.H||i===R.H
      a.subVectors(pose[i],pos[i])
      if(dead){
        if(i===WAIST){a.subVectors(pose[i],anchorAt).applyQuaternion(turn).add(anchorAt).sub(pos[i]);v.x+=a.x*anchor*h;v.z+=a.z*anchor*h;v.y+=75*a.y*h}
        else if(trunk||i===CROWN){
          // Turn toward the direction of the fall while there is any fight left.
          a.subVectors(pose[i],pose[WAIST]).applyQuaternion(turn).add(pos[WAIST]).sub(pos[i])
          v.addScaledVector(a,steer*h);drift.addScaledVector(a,steer*h*mass[i])
        }
      }
      else{v.addScaledVector(a,(trunk?anchor:.35*anchor)*h);v.y+=GRAVITY*h}
    }
    // Muscles are internal forces. Whatever they gave the limbs, the body
    // as a whole gives back.
    drift.divideScalar(MASS)
    for(let i=0;i<COUNT;i++){
      const v=vel[i].sub(drift)
      // Damp motion relative to the actor, so a long fall is not air drag.
      v.sub(travel).multiplyScalar(exp(-(dead?1.5:9)*h))
      const speed=v.length();if(speed>24)v.multiplyScalar(24/speed)
      v.add(travel)
      last[i].copy(pos[i]);pos[i].addScaledVector(v,h)
    }
    for(let n=0;n<8;n++)solve(floor)
    for(let i=0;i<COUNT;i++){
      const v=vel[i].subVectors(pos[i],last[i]).divideScalar(h)
      if(pos[i].y<=floor+radius[i]*scale*girth+.002){
        const grip=exp(-(dead?13:5)*h)
        v.x*=grip;v.z*=grip;v.y=max(0,v.y)*.3
      }
    }
  }
  function aim(bone,parent,from,to,down,out,weight,slot){
    baseQ.multiplyQuaternions(parent,bone.quaternion)
    a.set(0,down?-1:1,0).applyQuaternion(baseQ)
    b.subVectors(pos[to],pos[from]).normalize()
    out.copy(swing.setFromUnitVectors(a,b)).multiply(baseQ)
    store(bone,parent,out,weight,slot)
  }
  function store(bone,parent,world,weight,slot){
    final[slot].copy(inverse.copy(parent).invert()).multiply(world)
    bone.quaternion.slerp(final[slot],weight)
  }
  const limbQ=new Quaternion()
  // A living fighter sets the sole down flat. Roll the ankle upright near
  // the street, then lift the hips by whatever is still below it.
  const footQ=new Quaternion(),corner=new Vector3()
  let sunk=0
  function level({foot},floor){
    foot.updateWorldMatrix(true,false)
    a.setFromMatrixPosition(foot.matrixWorld)
    const near=1-smooth((a.y-floor)/scale,.12,.3)
    if(near<=0)return
    foot.getWorldQuaternion(footQ)
    b.set(0,0,1).applyQuaternion(footQ).setY(0)
    if(b.lengthSq()>1e-4){
      swing.setFromAxisAngle(a.set(0,1,0),Math.atan2(b.x,b.z))
      foot.parent.getWorldQuaternion(inverse).invert()
      foot.quaternion.slerp(inverse.multiply(swing),near)
      foot.updateWorldMatrix(false,false)
    }
    for(const x of [-.086,.086])for(const z of [-.081,.189])
      sunk=max(sunk,floor+.004-corner.set(x,-.1035,z).applyMatrix4(foot.matrixWorld).y)
  }
  function write(weight,floor){
    sunk=0
    pelvis(pos,pelvisQ);thorax(pos,chestQ)
    root.getWorldQuaternion(worldQ)
    seat.addVectors(pos[L.H],pos[R.H]).multiplyScalar(.5)
    root.worldToLocal(seat)
    // Someone still standing steers with the trunk. The clip decides how the
    // torso folds around the hit. Physics owns the limbs hanging off it.
    const trunk=dead?weight:.15*weight
    hips.position.lerp(seat,trunk)
    store(hips,worldQ,pelvisQ,trunk,0);store(chest,pelvisQ,chestQ,trunk,1)
    aim(head,chestQ,NECK,CROWN,false,limbQ,weight,2)
    for(const [i,n] of [L,R].entries()){
      const {arm,elbow}=arms[i],{thigh,calf}=legs[i]
      aim(arm,chestQ,n.S,n.E,true,poseQ,weight,3+i*2)
      aim(elbow,poseQ,n.E,n.F,true,limbQ,weight,4+i*2)
      aim(thigh,pelvisQ,n.H,n.K,true,poseQ,weight,7+i*2)
      aim(calf,poseQ,n.K,n.A,true,limbQ,weight,8+i*2)
      if(!dead)level(legs[i],floor)
    }
    if(sunk>0)hips.position.y+=sunk/scale
  }
  // Turn a bone by a world-space rotation on top of its animated pose.
  function turnBone(slot,delta,weight){
    const bone=bones[slot]
    bone.parent.getWorldQuaternion(inverse).invert()
    final[slot].copy(inverse).multiply(delta).multiply(animated[slot])
    bone.quaternion.slerp(final[slot],weight)
    bone.updateWorldMatrix(false,false)
  }
  function turnLimb(slot,from,to,parent,out,weight){
    a.subVectors(pose[to],pose[from]).normalize().applyQuaternion(parent)
    b.subVectors(pos[to],pos[from]).normalize()
    out.setFromUnitVectors(a,b).multiply(parent)
    turnBone(slot,out,weight)
  }
  const animated=bones.map(()=>new Quaternion()),clip=bones.map(()=>new Quaternion()),clipAt=new Vector3()
  const pelvisD=new Quaternion(),chestD=new Quaternion(),limbD=new Quaternion(),lowD=new Quaternion()
  let posed=false
  function release(){
    if(!posed)return
    posed=false;base.position.copy(clipAt)
    for(const [i,bone] of bones.entries())bone.quaternion.copy(clip[i])
  }
  function keepClip(){
    clipAt.copy(base.position);posed=true
    for(const [i,bone] of bones.entries())clip[i].copy(bone.quaternion)
  }
  function moveBase(world){
    base.position.copy(base.parent.worldToLocal(world))
    base.updateWorldMatrix(false,false)
  }
  function transfer(weight){
    for(const [i,bone] of bones.entries())bone.getWorldQuaternion(animated[i])
    pelvis(pose,poseQ);pelvis(pos,pelvisQ);pelvisD.copy(pelvisQ).multiply(poseQ.invert())
    thorax(pose,poseQ);thorax(pos,chestQ);chestD.copy(chestQ).multiply(poseQ.invert())
    if(dead){
      turnBone(0,pelvisD,1)
      // The base may sit anywhere. Put the middle of the hips where it fell.
      root.updateMatrixWorld(true)
      a.setFromMatrixPosition(legs[0].thigh.matrixWorld);b.setFromMatrixPosition(legs[1].thigh.matrixWorld)
      seat.addVectors(pos[L.H],pos[R.H]).sub(a).sub(b).multiplyScalar(.5)
      moveBase(seat.add(a.setFromMatrixPosition(base.matrixWorld)))
    }
    // Someone who keeps fighting keeps their stance. The hit runs through
    // the trunk, the head and the arms.
    turnBone(1,chestD,dead?1:.4*weight)
    turnLimb(2,NECK,CROWN,chestD,limbD,weight*(dead?1:.8))
    for(const [i,n] of [L,R].entries()){
      turnLimb(3+i*2,n.S,n.E,chestD,limbD,weight);turnLimb(4+i*2,n.E,n.F,limbD,lowD,weight)
      if(!dead)continue
      turnLimb(7+i*2,n.H,n.K,pelvisD,limbD,1);turnLimb(8+i*2,n.K,n.A,limbD,lowD,1)
    }
  }
  // Call after the clips have posed the rig. Overwrites that pose with the
  // simulated one, handing back to the clips as a fighter finds their feet.
  function update(dt,floor){
    if(!on)return
    if(base)keepClip()
    if(frozen){
      hips.position.copy(seat)
      for(const [i,bone] of bones.entries())bone.quaternion.copy(final[i])
      return
    }
    age+=dt
    if(!dead&&age>=length){on=false;return}
    sample()
    // A moving platform carries everyone lying on it.
    if(frame){
      drift.copy(frame.getWorldPosition(a)).sub(frameAt);frameAt.copy(a);anchorAt.add(drift)
      for(let i=0;i<COUNT;i++)pos[i].add(drift)
    }
    a.setFromMatrixPosition(root.matrixWorld)
    if(dt>0)travel.subVectors(a,anchorAt).divideScalar(dt).clampLength(0,60)
    anchorAt.copy(a)
    const n=max(1,min(8,ceil(dt*120-.01)))
    if(dt>0)for(let i=0;i<n;i++)step(dt/n,floor)
    const weight=dead?1:1-smooth(age,length*.5,length)
    base?transfer(weight):write(weight,floor)
    const down=pos[WAIST].y-floor<.42*scale
    settled=down?settled+dt:0
    if(dead){
      // Particles are spheres. Once down, rest the actual shell, backpack
      // and all, on the street by measuring the skinned bounds.
      if(age>.42&&age>check){
        check=age+.07
        hips.updateMatrixWorld(true);body?.skeleton?.update();body?.computeBoundingBox?.()
        const low=body?.boundingBox?bounds.copy(body.boundingBox).applyMatrix4(body.matrixWorld).min.y:floor+.009
        const need=floor+.009-low
        rise=down||need>0?need:0
      }
      lift+=(rise-lift)*(1-exp(-dt*24))
      if(base){a.setFromMatrixPosition(base.matrixWorld);a.y+=lift;moveBase(a)}
      else hips.position.y+=lift/scale
      seat.copy(hips.position)
    }
    // Hold the resting pose in local space before the body is retired.
    if(dead&&(age>2.55||settled>.8&&age>1.9))frozen=true
  }
  return {start,update,release,stop(){on=frozen=false},nodes:pos,
    get fatal(){return on&&dead},
    get active(){return on},get resting(){return frozen},
    error(){let e=0;for(const [i,[p,q]] of rigid.entries())e=max(e,abs(pos[p].distanceTo(pos[q])/rest[i]-1));return e}}
}
