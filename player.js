const film = document.querySelector('dialog');
const replay = film.querySelector('video');
const reducedMotion = window.matchMedia('(prefers-reduced-motion: reduce)');
const timeLabel = seconds => Math.floor(seconds / 60) + ':' + String(Math.floor(seconds % 60)).padStart(2, '0');

function setupPlayer(player) {
  const video = player.querySelector('video');
  const chapters = [...player.querySelectorAll('[data-start]')];
  player.append(document.querySelector('#controls').content.cloneNode(true));
  const toggle = player.querySelector('.toggle');
  const speed = player.querySelector('.speed');
  const expand = player.querySelector('.expand');
  const seek = player.querySelector('input');
  const clock = player.querySelector('.clock');
  const duration = player.querySelector('.duration');
  const menu = player.querySelector('.chapters');
  let active = -1;
  let visible = false;
  let wantsPlay = !reducedMotion.matches;

  function update() {
    const t = video.currentTime;
    const length = video.duration;
    if (!Number.isFinite(length) || !length) return;
    const chapter = chapters.filter(button => Number(button.dataset.start) <= t + .001).length - 1;
    if (chapter !== active) {
      chapters.forEach((button, i) => button.setAttribute('aria-pressed', String(i === chapter)));
      active = chapter;
    }
    clock.textContent = timeLabel(t);
    seek.value = t;
    seek.style.setProperty('--elapsed', (100 * t / length) + '%');
    seek.setAttribute('aria-valuetext', timeLabel(t) + ' of ' + timeLabel(length));
  }

  function ready() {
    if (!Number.isFinite(video.duration)) return;
    duration.textContent = timeLabel(video.duration);
    seek.max = video.duration;
    update();
  }

  function setPlaying() {
    player.classList.toggle('playing', !video.paused);
    toggle.setAttribute('aria-label', video.paused ? 'Play' : 'Pause');
  }

  function playIfVisible() {
    if (wantsPlay && visible && !film.open && !document.hidden) {
      video.play().catch(setPlaying);
    } else {
      video.pause();
    }
  }

  function togglePlayback() {
    wantsPlay = video.paused;
    playIfVisible();
  }

  menu.hidden = false;
  video.controls = false;
  video.addEventListener('loadedmetadata', ready);
  video.addEventListener('durationchange', ready);
  video.addEventListener('timeupdate', update);
  video.addEventListener('seeked', update);
  video.addEventListener('pause', setPlaying);
  video.addEventListener('play', setPlaying);
  video.addEventListener('click', togglePlayback);
  toggle.addEventListener('click', togglePlayback);
  seek.addEventListener('input', () => {
    video.currentTime = Number(seek.value);
    update();
  });
  chapters.forEach(button => button.addEventListener('click', () => {
    video.currentTime = Number(button.dataset.start);
    wantsPlay = true;
    playIfVisible();
    update();
  }));

  speed.addEventListener('click', () => {
    const rates = [1, 2, .5];
    video.playbackRate = rates[(rates.indexOf(video.playbackRate) + 1) % rates.length];
    speed.textContent = video.playbackRate + '×';
    speed.setAttribute('aria-label', 'Playback speed, ' + speed.textContent);
  });
  expand.hidden = !document.fullscreenEnabled && !video.webkitEnterFullscreen;
  expand.addEventListener('click', async () => {
    if (document.fullscreenElement) await document.exitFullscreen();
    else if (document.fullscreenEnabled) await player.requestFullscreen();
    else video.webkitEnterFullscreen();
  });
  document.addEventListener('fullscreenchange', () => {
    const full = document.fullscreenElement === player;
    expand.setAttribute('aria-label', full ? 'Exit fullscreen' : 'Enter fullscreen');
  });

  // Only resume a visible film when the reader has not explicitly paused it.
  new IntersectionObserver(([entry]) => {
    visible = entry.isIntersecting;
    playIfVisible();
  }).observe(player);
  document.addEventListener('visibilitychange', playIfVisible);
  film.addEventListener('close', playIfVisible);
  reducedMotion.addEventListener('change', () => {
    if (reducedMotion.matches) {
      wantsPlay = false;
      video.pause();
    }
  });
  ready();
}

document.querySelectorAll('.player').forEach(setupPlayer);

// Keep direct media links usable with JavaScript disabled or in a new tab.
if (film.showModal) {
  const example = film.querySelector('.example');
  const watch = film.querySelector('.watch-full');
  const title = film.querySelector('#replay-title');
  const modes = [...film.querySelectorAll('.versions button')];
  const prefixes = { original: '', moved: 'move-', geometry: 'geometry-' };
  const cameras = [...film.querySelectorAll('.cameras button')];
  const compact = window.matchMedia('(max-width: 759px)');
  let task, selectedCamera;

  function showCamera(index) {
    selectedCamera = index;
    replay.style.setProperty('--view', index * 50 + '%');
    cameras.forEach((camera, i) => {
      camera.disabled = !compact.matches;
      if (compact.matches) camera.setAttribute('aria-pressed', String(i === index));
      else camera.removeAttribute('aria-pressed');
    });
  }

  function loadReplay(mode) {
    film.classList.remove('show-example');
    example.hidden = true;
    example.removeAttribute('src');
    const handoff = task === 'handoff-views.mp4';
    film.classList.toggle('handoff', handoff);
    title.textContent = handoff ? 'Marker handoff' : document.querySelector('table a[href="assets/' + task + '"]').textContent;
    const names = handoff || mode === 'moved' ? ['Overhead', 'Front', 'Side'] : ['Overhead', 'Left wrist', 'Right wrist'];
    cameras.forEach((camera, i) => camera.textContent = names[i]);
    modes.forEach(button => {
      button.setAttribute('aria-pressed', String(button.dataset.mode === mode));
    });
    showCamera(0);
    replay.src = 'assets/' + prefixes[mode] + task;
    if (!film.open) film.showModal();
    replay.play().catch(() => {}); // Native controls remain available if autoplay is blocked.
  }

  watch.addEventListener('click', () => {
    loadReplay(watch.dataset.recording);
    film.querySelector('.versions [aria-pressed="true"]').focus();
  });
  modes.forEach(button => button.addEventListener('click', () => loadReplay(button.dataset.mode)));
  cameras.forEach((camera, i) => camera.addEventListener('click', () => showCamera(i)));
  compact.addEventListener('change', () => showCamera(selectedCamera ?? 0));
  document.querySelectorAll('a[href$=".mp4"], td a[href$=".webp"]').forEach(link => {
    const cell = link.closest('td');
    const videoLink = cell ? cell.parentElement.querySelector('th a') : link;
    const file = videoLink.getAttribute('href').split('/').pop();
    const condition = cell && cell.closest('table').tHead.rows[0].cells[cell.cellIndex];
    if (cell) {
      link.title = videoLink.textContent + ' · ' + condition.textContent;
      link.setAttribute('aria-label', link.textContent + ' · Watch ' + link.title);
    }
    link.addEventListener('click', event => {
      if (event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
      event.preventDefault();
      document.querySelectorAll('.player video').forEach(video => video.pause());
      // A previous dialog's close event may still be queued on a fast switch.
      if (replay.hasAttribute('src')) releaseReplay();
      task = file.replace(/^move-/, '');
      if (cell) {
        film.classList.add('show-example');
        example.hidden = false;
        watch.dataset.recording = condition.dataset.recording;
        title.textContent = link.title;
        example.src = link.href;
        film.showModal();
      } else {
        loadReplay(file.startsWith('move-') ? 'moved' : 'original');
      }
    });
  });
  film.querySelector('.close').addEventListener('click', () => film.close());
  film.addEventListener('click', event => {
    if (event.target === film) film.close();
  });
  function releaseReplay() {
    film.classList.remove('handoff');
    example.removeAttribute('src');
    replay.pause();
    replay.removeAttribute('src');
    replay.load();
  }
  film.addEventListener('close', () => {
    if (!film.open) releaseReplay();
  });
}

const links = [...document.querySelectorAll('nav a')];
const sections = links.map(link => document.querySelector(link.hash));
function trackSection() {
  let current = sections.filter(section => section.getBoundingClientRect().top < Math.min(155, innerHeight * .24)).pop();
  if (innerHeight + scrollY >= document.documentElement.scrollHeight - 2) {
    const target = document.querySelector(':target')?.closest('section');
    current = target && target.getBoundingClientRect().top >= 0 ? target : sections.at(-1);
  }
  links.forEach((link, i) => {
    if (sections[i] === current) link.setAttribute('aria-current', 'location');
    else link.removeAttribute('aria-current');
  });
}
window.addEventListener('scroll', trackSection, { passive: true });
window.addEventListener('resize', trackSection);
window.addEventListener('hashchange', trackSection);
trackSection();

const copyBib = document.getElementById('copy-bib');
if (copyBib && navigator.clipboard?.writeText) {
  copyBib.hidden = false;
  let resetLabel;
  copyBib.addEventListener('click', async () => {
    const bib = document.getElementById('bibtex');
    try {
      await navigator.clipboard.writeText(bib.textContent);
      copyBib.textContent = 'Copied';
    } catch {
      window.getSelection().selectAllChildren(bib);
      copyBib.textContent = 'Copy selection';
    }
    clearTimeout(resetLabel);
    resetLabel = setTimeout(() => { copyBib.textContent = 'Copy BibTeX'; }, 2000);
  });
}
