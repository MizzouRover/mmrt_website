// Fills in the leaderboard and play counts on the Drive page. Times saved in this browser show in gold.
const clock = s => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
const seconds = text => String(text).split(':').reduce((sum, part) => sum * 60 + Number(part), 0);
const plain = name => String(name).replace(/[^\w .'-]/g, '').trim(); // the sheet used to drop symbols from names
const board = document.getElementById('board');
const runs = (window.BOARD || []).map(run => ({ ...run, time: seconds(run.time) }));

try {
  for (const run of JSON.parse(localStorage.getItem('mmrt-times') || '[]')) runs.push({ ...run, name: `${run.name} (this browser)`, saved: run.name, me: true });
} catch { /* storage is blocked, so there is nothing of ours to show */ }

function draw() {
  runs.sort((a, b) => a.time - b.time);
  board.replaceChildren(...runs.slice(0, 10).map((run, i) => {
    const row = document.createElement('tr');
    if (run.me) row.className = 'me';
    for (const text of [i + 1, run.name, run.mode, clock(run.time)]) row.insertCell().textContent = text;
    return row;
  }));
}
draw();

const read = query => fetch(window.GAME_DATA + query).then(reply => reply.json());
if (window.GAME_DATA) {
  read('').then(times => { runs.push(...times.filter(run => run.time > 0 && run.name && !runs.some(mine => mine.me && plain(mine.saved) === plain(run.name) && Math.abs(mine.time - run.time) < 0.06))); draw(); }).catch(() => {});
  read('?stats=1').then(total => {
    if (!(total.runs > 0)) return;
    const set = (id, text) => { document.getElementById(id).textContent = text.toLocaleString('en-US'); };
    const hours = total.seconds >= 7200;
    set('runs', total.runs);
    set('tasks', total.tasks);
    set('finished', total.finished);
    set('time', Math.round(total.seconds / (hours ? 3600 : 60)));
    if (!hours) document.getElementById('timeunit').textContent = 'minutes driven';
    document.getElementById('stats').hidden = false;
  }).catch(() => {});
}
