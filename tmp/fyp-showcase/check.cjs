const {createCanvas,loadImage}=require('C:/Users/lenovo/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/@napi-rs/canvas')
const fs=require('fs'),path=require('path')
const out='../../VisibleSim Demo - Zahraa and Eva'
async function show(name,list,w,h,m){
 let canv=createCanvas(m*w,Math.ceil(list.length/m)*h),ctx=canv.getContext('2d')
 ctx.fillStyle='#263340';ctx.fillRect(0,0,canv.width,canv.height)
 for(let i=0;i<list.length;i++){
   let im=await loadImage(list[i])
   let a=Math.min(w/im.width,(h-1)/im.height)
   ctx.drawImage(im,i%m*w,Math.floor(i/m)*h,im.width*a,im.height*a)
 }
 fs.writeFileSync(name+'.jpg',canv.toBuffer("image/jpeg",90))
}
function files(d){return fs.readdirSync(d).filter(x=>x.endsWith('.png')).sort().map(f=>path.join(d,f))}
;(async()=>{
 await show('posters',files(out+'/Images'),555,313,2)
 let files2=fs.readdirSync('.').filter(f=>f.startsWith('sample')&&f.endsWith('.png')).sort((a,b)=>a.localeCompare(b,undefined,{numeric:true}))
 if(files2.length)await show('steps',files2,314,177,5)
 let base='../../integration/river-bridge-ladder-fixed-2026-11-25/test-results/'
 await show('source',files('cityshots').concat(files(base+'rerouting/screenshots'),files(base+'live-safety-2026-12-06/screenshots')),350,249,4)
})()
