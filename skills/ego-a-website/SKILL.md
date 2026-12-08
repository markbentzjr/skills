---
name: ego-a-website
description: Use when the user asks to open, visit, show, browse, or look at a website in the browser (e.g. "ego this site", "open example.com", "show me this page"). Drives ego-browser and always leaves the result open and visible in Ego Lite for the user instead of closing it.
---

# ego-a-website

Open a website with ego-browser so the user can see it. Ego Lite is a real,
visible Chromium window — the user watches the agent cursor work — so this
skill adds one hard rule on top of the `ego-browser` skill: **the result Page
stays open in the browser when the reply ends.**

## Workflow

1. Invoke the `ego-browser` skill and follow its guide (run `ego-browser skill`
   if the guide is not already loaded this session).
2. Create or reuse one task space for the goal, navigate `p1` with
   `page.goto(url)`, and do any interaction the request needs.
3. Report back the page title/URL and tell the user it is open in Ego Lite.

## Always leave it visible

End every reply's browser work with `finish()` that keeps each result Page —
never `keep: []` in this workflow:

```js
const task = await taskSpace(7); // taskSpaceId printed earlier in this reply
await task.finish({ keep: ["p1"] }); // keep every Page the user should see
```

If the user needs to interact with the site right away (log in, click around,
handle a human check), hand control to them instead of finishing, and tell
them what to do:

```js
await task.handOff();
```

## Common mistakes

- `finish({ keep: [] })` closes the space — the tab disappears and the user
  never sees the site. Never use it here.
- Don't open a new Page per URL; reuse `p1` with `goto()`.
- Don't reach for `webfetch` or another headless tool when the user asked to
  see the site — the point of this skill is the visible browser window.
