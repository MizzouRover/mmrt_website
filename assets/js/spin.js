// Turns the rover on the Home page by swapping between pictures taken every 10 degrees.
const spin = document.querySelector('.spin');
const picture = spin.querySelector('img');
const frames = Array.from({ length: 36 }, (_, i) =>
  picture.src.replace('00.webp', String(i).padStart(2, '0') + '.webp'));
const still = matchMedia('(prefers-reduced-motion: reduce)');
const loaded = [];
let current = 0;
let ready = false;
let inView = false;
let held = false;
let turning = 0;
let timer = 0;

function show(frame) {
  current = (frame % 36 + 36) % 36;
  picture.src = frames[current];
  spin.setAttribute('aria-valuenow', current * 10);
}

// One full turn, slowing to a stop. It repeats every 8 seconds while the rover is on screen.
function turn() {
  stop();
  if (!ready || !inView || held || document.hidden || still.matches) return;
  const from = current;
  const start = performance.now();
  turning = requestAnimationFrame(function step(now) {
    const time = Math.min(Math.max(now - start, 0) / 3500, 1);
    show(from + Math.round(36 * (1 - (1 - time) ** 2)));
    if (time < 1) turning = requestAnimationFrame(step);
    else timer = setTimeout(turn, 8000);
  });
}

function stop() {
  cancelAnimationFrame(turning);
  clearTimeout(timer);
}

// Someone took over, so wait before turning again.
function pause() {
  stop();
  timer = setTimeout(turn, 8000);
}

// Download the other pictures after the page is ready, and keep them so turning is instant.
addEventListener('load', async () => {
  for (const src of frames) {
    const image = new Image();
    image.src = src;
    loaded.push(image);
  }
  await Promise.allSettled(loaded.map(image => image.decode()));
  ready = true;
  turn();
});

// Turn again when the rover scrolls back into view, or when someone returns to this tab.
new IntersectionObserver(([entry]) => {
  inView = entry.isIntersecting;
  turn();
}, { threshold: 0.5 }).observe(spin);
document.addEventListener('visibilitychange', turn);

spin.addEventListener('pointerdown', down => {
  held = true;
  stop();
  const start = current;
  const step = spin.offsetWidth / 24;
  const move = e => show(start - Math.round((e.clientX - down.clientX) / step));
  const release = () => {
    held = false;
    pause();
    removeEventListener('pointermove', move);
    removeEventListener('pointerup', release);
    removeEventListener('pointercancel', release);
  };
  addEventListener('pointermove', move);
  addEventListener('pointerup', release);
  addEventListener('pointercancel', release);
});

spin.addEventListener('keydown', e => {
  const direction = { ArrowLeft: 1, ArrowDown: 1, ArrowRight: -1, ArrowUp: -1 }[e.key];
  if (!direction) return;
  e.preventDefault();
  pause();
  show(current + direction);
});
