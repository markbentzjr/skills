---
name: web-motion
description: Use when building or restyling a website, landing page, or web UI that looks flat, static, or AI-generic and needs scroll reveals, smooth scrolling, page transitions, micro-interactions, 3D, carousels, physics, typewriter text, or generative/canvas art. Covers choosing among GSAP, Motion, Anime.js, Lenis, Three.js / React Three Fiber, PixiJS, Swiper, Lottie, Barba.js, Theatre.js, Paper.js, Typed.js, Matter.js, p5.js, and AOS.
---

# web-motion

Sixteen proven libraries for motion, scroll, art, physics, carousels, and 3D —
plus the judgment of when the browser platform already does the job. Sites
that feel agency-designed typically use one to three of these, never all
sixteen. One strong, intentional effect beats five gimmicks.

## Platform first

Before adding any dependency, check whether the browser does it natively:

| Need | Native answer | Add a library when |
| --- | --- | --- |
| Sections reveal on scroll | CSS scroll-driven animations (`animation-timeline: view()` + `animation-range: entry`) — Baseline since Oct 2026. Gate with `@supports ((animation-timeline: view()) and (animation-range: entry))`; decorative effects need no fallback | Scrubbed multi-step choreography, pinning, or exact-control timing → GSAP ScrollTrigger |
| Page/view transitions | View Transitions API (`document.startViewTransition()` for SPA state changes, cross-document `@view-transition` for multi-page sites) | A full SPA-like pipeline with prefetching and lifecycle hooks on a multi-page site → Barba.js |
| Hover/focus/entry micro-states | CSS transitions with `@starting-style` and `transition-behavior: allow-discrete` | Spring physics feel or sequenced multi-element timing → Motion / GSAP / Anime.js |
| Carousels that just auto-scroll logos | Pure CSS marquee (duplicated row, `translateX` keyframes, pause on hover) | Touch drag, snapping, real slider behavior → Swiper |

Whatever ships: animate only `transform` and `opacity` where possible, and
respect reduced motion. Opt in per-rule with
`@media (prefers-reduced-motion: no-preference)`, or dampen parameters inside
`@media (prefers-reduced-motion: reduce)` — **never** the global
`* { animation-duration: 0.01ms }` hack, which makes some animations more
jarring and breaks logic waiting on `animationend`. Keep non-spatial
transitions (color/background on links and buttons) enabled. In JS, gate
setup with `matchMedia('(prefers-reduced-motion: no-preference)')` — render
the final state statically when motion is reduced, never leave content at
`opacity: 0`. Auto-playing or persistent motion needs a visible pause control
(WCAG 2.2.2); nothing flashes more than three times per second.

## Pick by job

| Job | Default choice | Why this one |
| --- | --- | --- |
| Choreographed timelines, scroll scrubbing/pinning, splitting text | **GSAP** | The pro standard; everything free since 3.13 (all ex-Club plugins: ScrollTrigger, SplitText, Flip, Draggable…) |
| React component micro-interactions, spring hover, layout/shared-element animation | **Motion** | React-first (`motion/react`), real spring physics, tiny API |
| Lightweight vanilla tweening on a simple page | **Anime.js** | One small API that animates anything |
| Smooth inertial scrolling | **Lenis** | The de-facto choice; official GSAP wiring and `lenis/react` wrapper |
| Designer-authored scene animation on a visual timeline | **Theatre.js** | Keyframe editor (`@theatre/studio`) drives any JS scene, incl. Three.js |
| After Effects / designer-exported animation | **Lottie** | Plays AE JSON via lottie-web |
| SPA-feel transitions on a multi-page site | **Barba.js** | After ruling out native cross-document view transitions |
| Self-typing headline | **Typed.js** | Battle-tested cursor, looping, HTML-string edge cases |
| 2D physics: gravity, collisions, draggable bodies | **Matter.js** | Full rigid-body engine in one file |
| Generative art, particle sketches, creative coding | **p5.js** | Simplest canvas sketch API; instance mode inside pages |
| Vector artwork that deforms with code | **Paper.js** | Vector/path semantics on canvas |
| High-performance 2D WebGL: big particle counts, games | **PixiJS** | WebGL/WebGPU renderer, huge sprite throughput |
| 3D in a vanilla site | **Three.js** | The standard WebGL engine |
| 3D in React | **React Three Fiber** + drei | Three.js as declarative components |
| Touch sliders, carousels, coverflow | **Swiper** | Mobile-first, modular, a11y-converted controls |
| Bare-bones attribute-driven scroll reveals | CSS first; **AOS** only for quick simple pages | AOS is barely maintained — fine for what it is, don't build on it |

## Choose one per overlap

- **One animation engine per project**: GSAP xor Motion xor Anime.js cover the
  same ground at different weights. React → Motion; heavy scroll choreography
  → GSAP; small vanilla page → Anime.js. Never tween the same element with two
  engines. Shipping two is defensible only when each owns a distinct job
  (e.g. GSAP for scroll scenes, Motion for component springs).
- **3D**: React project → React Three Fiber (it *is* Three.js underneath);
  vanilla → Three.js. Never mix imperative `new THREE.Scene()` and R3F in the
  same tree.
- **Canvas 2D**: raw performance/particles → PixiJS; quick art sketch → p5.js;
  editing vector paths → Paper.js. One per project.
- **One scroll-reveal mechanism**: CSS `view()` xor ScrollTrigger xor AOS —
  layering them double-animates elements.
- **Lenis conflicts**: disable `scroll-behavior: smooth` in CSS when Lenis is
  active (they fight), and don't combine with GSAP ScrollSmoother — same job.

## Pairings that work

- **Lenis + GSAP ScrollTrigger** — the classic smooth-scroll-plus-scrub stack.
  The wiring is mandatory or ScrollTrigger misreads positions:

  ```js
  const lenis = new Lenis()
  lenis.on('scroll', ScrollTrigger.update)
  gsap.ticker.add((time) => lenis.raf(time * 1000))
  gsap.ticker.lagSmoothing(0)
  ```

- **R3F + drei + Motion** — 3D hero scene with springy HTML overlay UI.
  Lazy-load the canvas (`React.lazy`/`Suspense`); Three.js is heavy.
- **Swiper + Lottie** — animated illustrations inside slider modules.
- **Barba.js + everything else** — scripts do not re-run on barba transitions;
  re-init ScrollTrigger, Lenis, galleries inside the transition's `afterEnter`
  hook and destroy them in `beforeLeave`.

## React notes

- GSAP in React: use the official `@gsap/react` `useGSAP()` hook or
  `gsap.context()` with cleanup — StrictMode double-invokes effects and
  unscoped tweens duplicate.
- Motion is the path of least resistance for anything component-scoped;
  drop to GSAP when you need scroll scrubbing or complex timelines.
- R3F v9 targets React 19. Cap `dpr` and use `frameloop="demand"` for
  mostly-static scenes.

## Workflow

Sketch → scroll → animation → details → publish.

1. **Sketch**: build the static layout and content first — motion can't save a
   weak layout.
2. **Scroll**: structure the scroll experience (Lenis? reveals? pinning?).
3. **Animation**: add the one hero effect the page is about.
4. **Details**: micro-interactions — hover springs, magnetic buttons,
   typewriter, marquee.
5. **Publish**: verify with `prefers-reduced-motion` emulated, on a real phone,
   and against jank (transform/opacity only).

## Library reference

When a library is chosen, read [libraries.md](libraries.md) for install
commands, minimal working snippets, and per-library gotchas for all sixteen.

## Common mistakes

- Installing several libraries up front "just in case" — pick per job, add one
  at a time.
- Animating `width`/`height`/`top`/`left` instead of `transform`/`opacity` —
  layout thrashing, visible jank.
- GSAP tweens firing before elements exist, or double-firing in React
  StrictMode — scope and clean up.
- Lenis active without the ScrollTrigger wiring — scroll-triggered animations
  fire at wrong positions.
- Lottie JSONs of several MB — keep them small or use dotLottie (`.lottie`)
  compression.
- Auto-playing carousels with no pause button — WCAG failure and user-hostile.
- Effects for their own sake — every animation should answer "what does this
  help the user understand or feel?"
