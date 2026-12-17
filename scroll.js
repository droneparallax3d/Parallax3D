(() => {
  const slider = document.querySelector('.compare input')
  const sample = slider.parentElement
  const reduce = matchMedia('(prefers-reduced-motion: reduce)')
  let touched = false, frame
  function stopPreview(){
    cancelAnimationFrame(frame)
    sample.style.setProperty('--split',slider.value+'%')
  }
  for(const event of ['input','focus','pointerdown','keydown']){
    slider.addEventListener(event,()=>{touched=true;stopPreview()})
  }
  function preview(){
    if(touched || reduce.matches) return
    const start=performance.now()
    function move(now){
      const t=Math.min(1,(now-start)/1900)
      const wave=Math.sin(2*Math.PI*t)*Math.sin(Math.PI*t)
      sample.style.setProperty('--split',(Number(slider.value)+31*wave)+'%')
      if(t<1) frame=requestAnimationFrame(move)
    }
    frame=requestAnimationFrame(move)
  }
  if(!window.IntersectionObserver || !Element.prototype.animate) return
  const active=new Set()
  function play(el,frames,duration=620,delay=0){
    if(reduce.matches) return
    const anim=el.animate(frames,{duration,delay,easing:'cubic-bezier(.2,.75,.3,1)',fill:'backwards'})
    active.add(anim)
    anim.onfinish=anim.oncancel=()=>active.delete(anim)
  }
  reduce.addEventListener('change',()=>{
    stopPreview()
    for(const anim of active) anim.cancel()
  })
  function enter(el,transform,delay=0){
    play(el,[{opacity:.2,transform},{opacity:1,transform:'none'}],660,delay)
  }
  const observer=new IntersectionObserver(entries=>{
    for(const {target:el,isIntersecting} of entries){
      if(!isIntersecting) continue
      observer.unobserve(el)
      if(reduce.matches) continue
      const group=(selector,transform,interval=85)=>{
        el.querySelectorAll(selector).forEach((item,i)=>enter(item,transform,i*interval))
      }
      if(el.matches('header')) group('.brand,nav,.git','translateY(-8px)')
      if(el.matches('.hero')) group('small,h1,p,aside','translateY(14px)')
      if(el.id==='insights') group('.stats a','translateY(12px) scale(.96)')
      if(el.matches('.tour')){
        group('button','translateX(-15px)')
        enter(el.querySelector('a'),'scale(.96)')
      }
      if(el.matches('.compare')) preview()
      if(el.matches('.plans article')){
        const art=el.querySelector('svg')
        play(art,[{clipPath:'inset(0 100% 0 0)'},{clipPath:'inset(0 0% 0 0)'}],1300)
        group('h3,p','translateY(10px)')
      }
      if(el.matches('.steps')) group(':scope > div','translateY(18px)',150)
      if(el.matches('.req')) group('tr','translateX(-12px)',100)
      if(el.matches('.cta')){
        play(el.querySelector('img'),[{opacity:.1,scale:'.88'}, {opacity:getComputedStyle(el.querySelector('img')).opacity,scale:'1'}],1350)
        group('small,h2,p','translateY(12px)')
      }
      if(el.matches('footer')) group('.foot>div,.legal','translateY(12px)')
    }
  },{threshold:.12})
  document.querySelectorAll('header,.hero,#insights,.tour,.compare,.plans article,.steps,.req,.cta,footer').forEach(el=>observer.observe(el))
  document.querySelectorAll('details').forEach(panel=>panel.addEventListener('toggle',()=>{
    if(panel.open) enter(panel.querySelector('p'),'translateY(-6px)')
  }))
  document.querySelectorAll('.tour button').forEach(btn=>btn.addEventListener('click',()=>{
    play(document.querySelector('.tour img'),[{opacity:.4,scale:'.98'},{opacity:1,scale:'1'}],380)
  }))
})()
