const {chromium}=require('C:/Users/lenovo/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright')
const fs=require('fs'),path=require('path'),{pathToFileURL}=require('url')
;(async()=>{
 const browser=await chromium.launch({channel:"msedge",headless:true})
 try{
  const page=await browser.newPage({viewport:{width:1420,height:1024}})
  page.setDefaultTimeout(7000)
  page.on('pageerror',e=>console.log('page-error',e.message))
  const dir=process.argv[2]||'../../VisibleSim Demo - Zahraa and Eva'
  await page.goto(pathToFileURL(path.resolve(dir,'Start here.html')).href)
  const check=async(play)=>{
     await page.waitForFunction(play=>{const v=document.querySelector('video');return v.readyState>=2&&v.duration>0&&(!play||v.currentTime>0)&&[...document.images].every(im=>im.naturalWidth>0)},play)
     console.log(await page.evaluate(()=>{let v=document.querySelector('video');return [document.querySelector('h1').innerText,v.videoWidth,v.videoHeight,v.duration]}))
  }
  await check(false)
  await page.screenshot({path:'local-gallery.png',fullPage:true})
  await page.locator('#play').click()
  await check(true)
  await page.locator('#play').click()
  await page.waitForFunction(()=>document.querySelector('video').paused)
  await page.locator('#seek').focus()
  await page.keyboard.press('End')
  await page.waitForFunction(()=>document.querySelector('video').currentTime>12)
  await page.locator('#expand').click()
  await page.waitForFunction(()=>!!document.fullscreenElement)
  await page.locator('#expand').click()
  await page.waitForFunction(()=>!document.fullscreenElement)
  console.log('Play, pause, seek and fullscreen verified')
  for(let i=0;i<8;i++){
   await page.locator('.chapter').nth(i).click()
   await check(true)
   if(await page.locator('#direct').isVisible()){
      await page.locator('#direct').click()
      await check(true)
   }
  }
  await page.locator('#tour').click()
  await check(true)
  await page.setViewportSize({width:390,height:830})
  const wide=await page.evaluate(()=>document.documentElement.scrollWidth-window.innerWidth)
  if(wide>1)throw Error('overflow '+wide)
  console.log('All gallery controls, posters, video starts and screenshot links passed.')
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
