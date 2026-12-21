# web-motion library reference

Integration cards for the sixteen libraries. Read the card you need; each has
install, minimal working usage, and the gotchas that bite. Package names are
current npm names — several libraries were renamed over the years.

## GSAP — choreographed animation engine

Repo: https://github.com/greensock/GSAP — `npm install gsap`

Everything is free since 3.13 (May 2025), including all former Club plugins
(ScrollTrigger, SplitText, Flip, Draggable, MorphSVG, ScrollSmoother) — same
public `gsap` package, no token. License bars using it to build a competing
site-builder; irrelevant for normal sites.

```js
import gsap from 'gsap'
import { ScrollTrigger } from 'gsap/ScrollTrigger'
gsap.registerPlugin(ScrollTrigger)

gsap.from('.card', {
  y: 60, opacity: 0, stagger: 0.1, ease: 'power3.out',
  scrollTrigger: { trigger: '.cards', start: 'top 80%' },
})
```

Gotchas:
- Register each plugin once, before use.
- In React use `@gsap/react`'s `useGSAP()` or `gsap.context()` + revert in
  cleanup — StrictMode double-invokes effects.
- `gsap.from()` tweens can leave content hidden if JS errors mid-way or the
  user has JS off — consider `gsap.fromTo()` or gating with reduced-motion.

## Motion — React-first springs and layout animation

Repo: https://github.com/motiondivision/motion — `npm install motion`

Formerly Framer Motion; the React import path is `motion/react`.

```jsx
import { motion } from 'motion/react'

<motion.div
  whileHover={{ scale: 1.03 }}
  transition={{ type: 'spring', stiffness: 300, damping: 20 }}
/>
```

Gotchas:
- Vanilla usage exists (`import { animate } from 'motion'`) but if you're
  vanilla all the way, GSAP or Anime.js are usually the better fit.
- `useReducedMotion()` is the correct way to dampen springs for reduced
  motion — don't just delete animations.
- `layout` animations are cheap to enable and expensive to overuse: apply to
  the few elements that reorder, not whole lists of hundreds.

## Anime.js — one small API for vanilla tweening

Repo: https://github.com/juliangarnier/anime — `npm install animejs`

v4 is a full rewrite — the import name changed and the API is modular.
Check the v4 docs; older tutorials (v3 `anime()` API) don't apply.

```js
import { animate, stagger } from 'animejs'

animate('.dot', { translateX: 250, rotate: '1turn', delay: stagger(50) })
```

## Lenis — smooth inertial scrolling

Repo: https://github.com/darkroomengineering/lenis — `npm install lenis`

Was `@studio-freight/lenis` — the current package is `lenis`.

```js
import Lenis from 'lenis'

const lenis = new Lenis()
function raf(time) { lenis.raf(time); requestAnimationFrame(raf) }
requestAnimationFrame(raf)
```

Gotchas:
- Set `html { scroll-behavior: auto }` — native smooth-scroll fights Lenis.
- React: use the `lenis/react` wrapper (`ReactLenis root`).
- With GSAP ScrollTrigger, the wiring snippet in SKILL.md is mandatory.
- Inertial scroll is itself motion — don't start Lenis under reduced motion.

## Theatre.js — designer-authored timeline animation

Repo: https://github.com/theatre-js/theatre — `npm install @theatre/core @theatre/studio`

A keyframe editor (studio) that can drive any JS values — DOM, Three.js
scenes, shaders — with animation saved as editable state.

```js
import { getProject } from '@theatre/core'
import studio from '@theatre/studio'
studio.initialize() // dev only — never ship the studio UI to production

const sheet = getProject('site').sheet('hero')
const obj = sheet.object('camera', { x: 0, zoom: 1 })
obj.onValuesChange((v) => { /* apply v.x / v.zoom */ })
```

Gotcha: strip or lazy-gate `@theatre/studio` out of production bundles; it
exists for authoring. The runtime state JSON is what ships.

## Lottie — After Effects exports

Repo: https://github.com/airbnb/lottie-web — `npm install lottie-web`

```js
import lottie from 'lottie-web'

lottie.loadAnimation({
  container: document.querySelector('#anim'),
  renderer: 'svg', loop: true, autoplay: true,
  path: '/anim.json', // or animationData: object
})
```

Gotchas:
- JSON files balloon fast — audit size; the dotLottie `.lottie` format is
  compressed (use `@lottiefiles/dotlottie-web` to play those).
- Autoplay + loop forever = persistent motion; needs a pause control and
  reduced-motion static fallback.
- `renderer: 'canvas'` scales better for many simultaneous animations.

## Barba.js — SPA-feel transitions on multi-page sites

Repo: https://github.com/barbajs/barba — `npm install @barba/core`

Check native cross-document view transitions first — they now cover simple
cross-fades with zero JS. Barba is for the full pipeline: prefetch, custom
sync/leave/enter choreography, per-namespace rules.

```js
import barba from '@barba/core'

barba.init({
  transitions: [{
    async leave(data) { /* animate out */ },
    async enter(data) { /* animate in */ },
    afterEnter(data) { /* RE-INIT all page scripts here */ },
  }],
})
```

Gotchas — this is where every barba integration goes wrong:
- Scripts inside the swapped container **do not execute** on transitions.
  All initialization (ScrollTrigger, Lenis, sliders, analytics) must run in
  `afterEnter`/`before` hooks and be torn down in `beforeLeave`.
- Unmanaged leaked ScrollTriggers/listeners across transitions cause
  double-animating elements and memory growth.

## Typed.js — self-typing headlines

Repo: https://github.com/mattboldt/typed.js — `npm install typed.js`

```js
import Typed from 'typed.js'

new Typed('#headline', {
  strings: ['Design that moves.', 'Motion with intent.'],
  typeSpeed: 50, backSpeed: 25, loop: true,
})
```

Gotcha: under reduced motion, don't init — render the final string statically.
Typing effects on critical headline content hurt nobody only when the full
text is in the HTML for non-JS/screen-reader users (use `stringsElement` or
put the text in place and type into a sibling).

## Matter.js — 2D physics

Repo: https://github.com/liabru/matter-js — `npm install matter-js`

```js
import Matter from 'matter-js'

const engine = Matter.Engine.create()
const box = Matter.Bodies.rectangle(400, 200, 80, 80)
Matter.Composite.add(engine.world, box)
// step with fixed timestep inside your own rAF loop:
Matter.Engine.update(engine, 1000 / 60)
```

Gotchas:
- `Matter.Render` is a debug renderer — designed sites draw their own layer
  (DOM elements or canvas sprites synced to body positions).
- Use a fixed timestep; variable dt makes collisions unstable.
- Sleep or remove off-screen bodies; hundreds of awake bodies drain battery.
- Decorative physics under reduced motion: freeze the world, don't simulate.

## p5.js — generative art sketches

Repo: https://github.com/processing/p5.js — `npm install p5`

Inside a designed page, use instance mode so globals don't leak and the
canvas lands in your container:

```js
import p5 from 'p5'

new p5((s) => {
  s.setup = () => s.createCanvas(600, 400)
  s.draw = () => { s.background(10); /* art */ }
}, document.querySelector('#sketch'))
```

Gotcha: a `draw()` loop at 60fps forever is battery drain — call
`s.noLoop()` for static art and `s.redraw()` on interaction, and pause when
the canvas scrolls out of view.

## Paper.js — vector art that deforms with code

Repo: https://github.com/paperjs/paper.js — `npm install paper`

```js
import paper from 'paper'

paper.setup(canvas)
const path = new paper.Path.Circle({ center: [100, 100], radius: 50 })
path.fillColor = 'crimson'
paper.view.onFrame = () => { path.rotate(0.5) }
```

Gotcha: Paper's strengths are boolean ops, path smoothing, and vector
manipulation — if the job is just sprites/particles at scale, that's PixiJS
territory, not Paper.

## PixiJS — high-performance 2D WebGL

Repo: https://github.com/pixijs/pixijs — `npm install pixi.js`

v8: initialization is async and the canvas is `app.canvas`.

```js
import { Application, Sprite, Texture } from 'pixi.js'

const app = new Application()
await app.init({ background: '#0a0a0a', resizeTo: window })
document.querySelector('#stage').appendChild(app.canvas)

const sprite = Sprite.from(Texture.WHITE)
app.stage.addChild(sprite)
```

Gotchas:
- v8 API differs from the many v7-and-earlier tutorials (`new Application(opts)`
  then sync use is dead — `await app.init()`).
- Use `ParticleContainer`/spritesheet textures for thousands of sprites.
- Still needs culling discipline: only WebGL-bound objects are cheap.

## Swiper — touch sliders and carousels

Repo: https://github.com/nolimits4web/swiper — `npm install swiper`

```js
import Swiper from 'swiper'
import { Navigation, Pagination, Autoplay } from 'swiper/modules'
import 'swiper/css'

new Swiper('.swiper', {
  modules: [Navigation, Pagination, Autoplay],
  slidesPerView: 'auto', loop: true,
  autoplay: { delay: 3000, pauseOnMouseEnter: true },
})
```

Gotchas:
- Autoplay must be pausable (WCAG): `pauseOnMouseEnter` plus a visible
  pause button — Swiper exposes `swiper.autoplay.stop()`.
- React: the official path is Swiper Element (`register()` from
  `swiper/element/bundle` + `<swiper-container>`); the old `swiper/react`
  wrapper is deprecated. React before 19 doesn't set properties on custom
  elements — use the `Object.assign(el, params)` + `initialize()` pattern
  from the official docs.
- Import only the modules you use; the bundle is modular for a reason.

## Three.js — vanilla 3D

Repo: https://github.com/mrdoob/three.js — `npm install three`

```js
import * as THREE from 'three'

const renderer = new THREE.WebGLRenderer({ antialias: true })
const scene = new THREE.Scene()
const camera = new THREE.PerspectiveCamera(50, w / h, 0.1, 100)
renderer.setAnimationLoop(() => renderer.render(scene, camera))
```

Gotchas:
- Heavy (~600kb min): lazy-load below the fold, cap `setPixelRatio` at 2 or
  less, dispose geometries/materials on unmount.
- Post-processing and controls live in `three/addons/` — import from there,
  not the old `examples/js` paths.
- In React, stop — use React Three Fiber instead.

## React Three Fiber — 3D as React components

Repo: https://github.com/pmndrs/react-three-fiber — `npm install @react-three/fiber @react-three/drei three`

```jsx
import { Canvas, useFrame } from '@react-three/fiber'
import { Float } from '@react-three/drei'

<Canvas camera={{ position: [0, 0, 5] }} dpr={[1, 2]}>
  <Float speed={2}>
    <mesh rotation={[0.4, 0.2, 0]}>
      <torusKnotGeometry args={[1, 0.3, 128, 32]} />
      <meshStandardMaterial color="#8884ff" />
    </mesh>
  </Float>
  <ambientLight intensity={0.5} />
  <directionalLight position={[5, 5, 5]} />
</Canvas>
```

Gotchas:
- v9 targets React 19 — check the peer range before mixing versions.
- `useFrame` code must not re-create objects per frame (allocate once).
- `frameloop="demand"` + `invalidate()` for mostly-static scenes; render a
  static frame under reduced motion.
- drei is the standard companion — don't hand-roll what `Float`, `Environment`,
  `ContactShadows`, `useGLTF` already do.

## AOS — attribute-driven scroll reveals (simple jobs only)

Repo: https://github.com/michalsnik/aos — `npm install aos`

```js
import AOS from 'aos'
import 'aos/dist/aos.css'
AOS.init({ once: true })
```
```html
<section data-aos="fade-up">…</section>
```

AOS is barely maintained — that's fine for the simple thing it does, but for
new work prefer CSS scroll-driven animations (no dependency) or ScrollTrigger
(control). Never layer AOS on top of either.
