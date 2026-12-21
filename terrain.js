const $ = s => document.querySelector(s)
const modes = [...document.querySelectorAll('.modes button')]
const motion = matchMedia('(prefers-reduced-motion: reduce)')
const scene = $('.scene')
const layers = modes.map((button,i)=>{
  const img = i ? scene.firstElementChild.cloneNode() : scene.firstElementChild
  img.src = 'img/view'+i+'.webp'
  img.alt = 'Sample terrain: '+button.textContent
  scene.append(img)
  button.onclick = () => { playing=false; show(i) }
  return img
})
let current=0, playing=!motion.matches, timer
function show(index){
  clearTimeout(timer)
  current=index
  modes.forEach((button,i)=>{
    button.setAttribute('aria-pressed',i===index)
    layers[i].classList.toggle('visible',i===index)
    layers[i].setAttribute('aria-hidden',i!==index)
  })
  $('#play').textContent=playing?'Ⅱ':'▶'
  $('#play').setAttribute('aria-label',(playing?'Pause':'Play')+' terrain animation')
  scene.classList.toggle('running',playing&&!document.hidden)
  if(playing&&!document.hidden) timer=setTimeout(()=>show((index+1)%3),4500)
}
$('#play').onclick=()=>{playing=!playing;show(current)}
motion.onchange=()=>{playing=!motion.matches;show(current)}
document.addEventListener('visibilitychange',()=>show(current))
show(0)
const tour=document.querySelectorAll('.tour button')
tour.forEach(btn=>btn.onclick=()=>{
  tour.forEach(b=>b.setAttribute('aria-pressed',b===btn))
  const img=$('.tour img')
  img.src=img.parentElement.href=btn.dataset.src
  img.alt=btn.textContent.slice(3)
})

const api='https://api.github.com/repos/droneparallax3d/Parallax3D'
async function get(path){
  const response=await fetch(api+path,{signal:AbortSignal.timeout(10000)})
  if(!response.ok) throw Error(response.status)
  return response.json()
}
async function totals(){
  let exe=0,pdf=0
  for(let page=1;;page++){
    const releases=await get('/releases?per_page=100&page='+page)
    for(const release of releases) for(const asset of release.assets){
      if(/\.exe$/i.test(asset.name)) exe+=asset.download_count
      if(/manual.*\.pdf$/i.test(asset.name)) pdf+=asset.download_count
    }
    if(releases.length<100) return [exe,pdf]
  }
}
async function refresh(){
  if(document.hidden) return
  try{
    const [repo,downloads]=await Promise.all([get(''),totals()])
    const values=[repo.stargazers_count,...downloads,repo.forks_count]
    document.querySelectorAll('.stats strong').forEach((el,i)=>el.textContent=values[i].toLocaleString())
    $('#stamp').textContent='Updated '+new Date().toLocaleTimeString([],{hour:'2-digit',minute:'2-digit'})
    $('#stamp').className='fresh'
  }catch{
    $('#stamp').className=''
    $('#stamp').textContent=/^Updated/.test($('#stamp').textContent)?$('#stamp').textContent.replace('Updated','Last updated'):'Live data unavailable right now'
  }
}
refresh()
setInterval(refresh,300000)
