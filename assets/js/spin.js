// Turns the rover on the Home page by swapping between pictures taken every 10 degrees.
const spin = document.querySelector('.spin');
const picture = spin.querySelector('img');
const frames = Array.from({ length: 36 }, (_, i) =>
  picture.src.replace('00.webp', String(i).padStart(2, '0') + '.webp'));
const loaded = [];
let current = 0;
let touched = false;

function show(frame) {
  current = (frame % 36 + 36) % 36;
  picture.src = frames[current];
  spin.setAttribute('aria-valuenow', current * 10);
}

// Download the other pictures after the page is ready, and keep them so turning is instant.
// Then make one full turn, slowing to a stop, unless someone has already grabbed the rover.
addEventListener('load', async () => {
  for (const src of frames) {
    const image = new Image();
    image.src = src;
    loaded.push(image);
  }
  await Promise.allSettled(loaded.map(image => image.decode()));
  if (matchMedia('(prefers-reduced-motion: reduce)').matches) return;
  const start = performance.now();
  requestAnimationFrame(function turn(now) {
    if (touched) return;
    const time = Math.min(Math.max(now - start, 0) / 3500, 1);
    show(Math.round(36 * (1 - (1 - time) ** 2)));
    if (time < 1) requestAnimationFrame(turn);
  });
});

spin.addEventListener('pointerdown', down => {
  touched = true;
  const start = current;
  const step = spin.offsetWidth / 24;
  const move = e => show(start - Math.round((e.clientX - down.clientX) / step));
  const stop = () => {
    removeEventListener('pointermove', move);
    removeEventListener('pointerup', stop);
    removeEventListener('pointercancel', stop);
  };
  addEventListener('pointermove', move);
  addEventListener('pointerup', stop);
  addEventListener('pointercancel', stop);
});

spin.addEventListener('keydown', e => {
  const turn = { ArrowLeft: 1, ArrowDown: 1, ArrowRight: -1, ArrowUp: -1 }[e.key];
  if (!turn) return;
  e.preventDefault();
  touched = true;
  show(current + turn);
});
