// The home page photos drift to the left in an endless loop. Swipe, drag or scroll sideways to move them.
const reel = document.querySelector(".photos");
const calm = matchMedia("(prefers-reduced-motion: reduce)");

// Repeat each row so the screen is always full. One set is a third of the row.
const rows = [...reel.children];
for (const row of rows) {
  const set = [...row.children];
  for (let copy = 0; copy < 2; copy++) {
    for (const photo of set) {
      const twin = photo.cloneNode();
      twin.alt = "";
      row.append(twin);
    }
  }
}

let offset = 0; // pixels moved to the left
let push = 0; // speed left over from a swipe, in pixels per millisecond
let held = null; // where the finger or mouse last was
let hover = false;
let last = performance.now();

function frame(now) {
  const time = Math.min(now - last, 50);
  last = now;
  if (!held) {
    const drift = hover || calm.matches ? 0 : reel.clientWidth < 800 ? 0.03 : 0.05;
    offset += (drift + push) * time;
    push *= 0.996 ** time;
  }
  for (const row of rows) {
    const width = row.scrollWidth / 3;
    row.style.transform = `translateX(${-(((offset % width) + width) % width)}px)`;
  }
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);

reel.addEventListener("pointerdown", (event) => {
  if (event.button) return;
  held = { x: event.clientX, time: event.timeStamp };
  push = 0;
  reel.setPointerCapture(event.pointerId);
});
reel.addEventListener("pointermove", (event) => {
  if (!held) return;
  const moved = held.x - event.clientX;
  const time = event.timeStamp - held.time;
  offset += moved;
  if (time) push = 0.6 * (moved / time) + 0.4 * push;
  held = { x: event.clientX, time: event.timeStamp };
});
reel.addEventListener("pointerup", (event) => {
  if (held && event.timeStamp - held.time > 80) push = 0;
  held = null;
});
reel.addEventListener("pointercancel", () => (held = null));
reel.addEventListener("pointerenter", (event) => (hover = event.pointerType === "mouse"));
reel.addEventListener("pointerleave", () => (hover = false));
reel.addEventListener(
  "wheel",
  (event) => {
    if (Math.abs(event.deltaX) <= Math.abs(event.deltaY)) return;
    event.preventDefault();
    offset += event.deltaX;
  },
  { passive: false },
);
