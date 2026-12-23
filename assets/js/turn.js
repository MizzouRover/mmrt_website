// Plays the pictures of a turning part in a loop while it's on screen.
// data-frames says how many pictures there are, named 00.webp, 01.webp and so on.
const part = document.querySelector('.turn');
const frames = Array.from({ length: Number(part.dataset.frames) }, (_, i) => {
  const image = new Image();
  image.src = part.src.replace('00.webp', String(i).padStart(2, '0') + '.webp');
  return image;
});
let current = 0;
let inView = false;

new IntersectionObserver(([entry]) => { inView = entry.isIntersecting; }).observe(part);

Promise.allSettled(frames.map(image => image.decode())).then(() => {
  if (matchMedia('(prefers-reduced-motion: reduce)').matches) return;
  setInterval(() => {
    if (!inView || document.hidden) return;
    current = (current + 1) % frames.length;
    part.src = frames[current].src;
  }, 110);
});
