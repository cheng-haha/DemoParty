// Model the scene, improve the control code, then test it without Astra.
(() => {
  const figure = document.getElementById('pipeline');
  const canvas = figure.querySelector('canvas');
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  const caption = figure.querySelector('figcaption');
  const dialog = document.querySelector('dialog');
  const reduce = matchMedia('(prefers-reduced-motion: reduce)');
  const stages = [
    [0,    'observe', 'Astra estimates sizes and positions.'],
    [2.3,  'build',   'Astra builds a simulation to match.'],
    [5.1,  'write',   'Astra writes the control code.'],
    [7.4,  'run',     'The code controls the simulated robot.'],
    [9.6,  'review',  'Astra reviews the trial.'],
    [11.5, 'edit',    'Astra revises the code.'],
    [13.4, 'run',     'We run the revised code in simulation.'],
    [15.6, 'review',  'The next trial guides another edit.'],
    [17.5, 'edit',    'Astra revises the code again.'],
    [19.4, 'run',     'We try the new version.'],
    [21.6, 'test',    'We test new layouts without Astra.']
  ];
  const duration = 26.6;
  const revisions = stages.map((_, i) => stages.slice(0, i).filter(([, a]) => a === 'edit').length);
  const ink = '#253344', blue = '#336abb', green = '#107863';
  const clamp = n => Math.max(0, Math.min(1, n));
  const ease = n => (1 - Math.cos(Math.PI * clamp(n))) / 2;
  let width, height, scale, time = 0, stage = -1;

  function stroke(path, color, weight = 1.5) {
    ctx.lineWidth = weight;
    ctx.strokeStyle = color;
    ctx.stroke(path);
  }

  function circle(x, y, r, fill, outline, weight) {
    const p = new Path2D();
    p.arc(x, y, r, 0, 2 * Math.PI);
    ctx.fillStyle = fill;
    ctx.fill(p);
    if (outline) stroke(p, outline, weight);
  }

  function box(x, y, w, h, r, fill, outline) {
    const p = new Path2D();
    p.roundRect(x, y, w, h, r);
    ctx.fillStyle = fill;
    ctx.fill(p);
    if (outline) stroke(p, outline);
  }

  // A rosette turns only while the model is working, never during a rollout.
  function astra(turn, active) {
    const angle = turn * Math.PI / 6;
    ctx.rotate(angle);
    const count = 16;
    for (let i = 0; i < count; i++) {
      const p = new Path2D();
      const stretch = 3 * Math.sin(5 * angle + 2 * Math.PI * i / count);
      p.ellipse(0, -21, 9 + stretch, 19, .5 + .13 * stretch, 0, 2 * Math.PI);
      stroke(p, active ? blue : '#52667e', 1.35);
      ctx.rotate(2 * Math.PI / count);
    }
    ctx.fillStyle = active ? blue : ink;
    ctx.fill(new Path2D('M0 -11 Q1 -1 11 0 Q1 1 0 11 Q-1 1 -11 0 Q-1 -1 0 -11'));
  }

  function policy(write, revision, locked) {
    box(-44, -32, 92, 72, 7, '#dfe4e8');
    box(-46, -36, 92, 72, 7, '#fff', ink);
    stroke(new Path2D('M-46 -21 H46'), ink, 1.3);
    for (let i = 0; i < 3; i++) circle(-37 + 7 * i, -28.5, 1.9, [blue, '#91abc5', '#c5d0dc'][i]);
    const lines = [
      [-34, -11, 18, blue], [-11, -11, 30, ink],
      [-25, -2, 26, ink], [6, -2, 17, '#a5724a'],
      [-16, 7, 41, blue], [-25, 16, 31, ink], [-34, 25, 23, '#778da5']
    ];
    lines.forEach(([x, y, len, color], i) => {
      let amount = clamp(write * lines.length - i);
      const edit = i === 4 || i === 5 ? clamp(revision) :
        i === 2 || i === 3 ? clamp(revision - 1) : 0;
      if (edit > 0) {
        if (edit > 0 && edit < .42) {
          amount = 1 - ease(edit / .42);
          color = '#b04c42';
          box(-38, y - 3.8, 77, 8, 2, '#fff0eb');
        } else if (edit >= .42 && amount > 0) {
          len = {2: 19, 3: 25, 4: 24, 5: 56}[i];
          color = green;
          box(-38, y - 3.8, 77 * amount, 8, 2, '#e0f4ea');
          amount *= ease((edit - .42) / .58);
        }
      }
      if (amount > 0) box(x, y - 1.65, len * amount, 3.3, 1.65, color);
    });
    if (locked) {
      ctx.translate(38, 25);
      ctx.scale(locked, locked);
      circle(0, 0, 16, green, '#fff', 2);
      stroke(new Path2D('M-5 1 V-4 A5 5 0 0 1 5 -4 V1'), '#fff', 2);
      box(-7, -2, 14, 11, 2, '#fff');
      circle(0, 3, 1.6, green);
    }
  }

  function link(x1, y1, x2, y2, radius) {
    const len = Math.hypot(x2 - x1, y2 - y1);
    ctx.save();
    ctx.translate(x1, y1);
    ctx.rotate(Math.atan2(y2 - y1, x2 - x1));
    box(-radius, -radius, len + 2 * radius, 2 * radius, radius, '#fff', ink);
    box(6, -radius + 2, len - 11, 3.4, 1.7, '#ced9e6');
    box(14, 1, 14, 2, 1, '#8198ae');
    ctx.restore();
  }

  function robot(progress, variant, alignment = 1) {
    // Solve the elbow from the wrist path. Link lengths and the base stay fixed.
    const reach = ease(progress / .4) - ease((progress - .55) / .33);
    const swing = ease((progress - .48) / .29) - ease((progress - .77) / .23);
    const grip = ease((progress - .37) / .12) - ease((progress - .76) / .12);
    const x = -27 - (11 - 6 * variant) * reach + 16 * swing + 14 * (1 - alignment);
    const y = -12 + 21 * reach - 7 * swing + 12 * (1 - alignment);
    const dx = x - 26, dy = y - 24;
    const distance = Math.hypot(dx, dy), upper = 54, lower = 46;
    const angle = Math.atan2(dy, dx) + Math.acos(
      (upper * upper + distance * distance - lower * lower) / (2 * upper * distance)
    );
    const ex = 26 + upper * Math.cos(angle), ey = 24 + upper * Math.sin(angle);
    stroke(new Path2D('M-55 43 H52'), '#b1bac3', 1.3);
    box(11, 31, 30, 10, 3, '#dbe3ea', ink);
    box(6, 39, 40, 4, 1.8, ink);
    link(26, 24, ex, ey, 9);
    link(ex, ey, x, y, 7.6);
    for (const [a, b, r] of [[26,24,11], [ex,ey,10]]) {
      circle(a, b, r, '#fbfcfe', ink, 1.7);
      circle(a, b, r * .68, ink);
      circle(a, b, r * .38, blue, '#c8dcfd', 1.2);
    }
    ctx.translate(x, y);
    box(-6, 3, 12, 9, 1, '#cad7e5', ink);
    box(-13, 10, 26, 7, 2, '#fbfcfe', ink);
    circle(0, 0, 7.5, '#edf3fa', ink);
    circle(0, 0, 4, blue);
    for (const side of [-1, 1]) {
      ctx.save();
      ctx.scale(side, 1);
      ctx.translate(10 - 6 * grip, 17);
      stroke(new Path2D('M0 0 V9 L-2.5 11'), ink, 3.2);
      ctx.restore();
    }
  }

  // The two workspaces share one arm geometry. The grid distinguishes the model.
  function scene(simulated, built, motion, variant) {
    box(-57, -47, 114, 95, 6, simulated ? '#eef4fb' : '#fffaf0');
    if (simulated) {
      const grid = new Path2D();
      for (let x = -45; x <= 45; x += 15) {
        grid.moveTo(x, -46);
        grid.lineTo(x, 47);
      }
      for (let y = -37; y <= 38; y += 15) {
        grid.moveTo(-56, y);
        grid.lineTo(56, y);
      }
      stroke(grid, '#d5e2f2', .8);
    } else {
      box(-54, 38, 106, 6, 2, '#dcc8a8');
      stroke(new Path2D('M-56 -31 V-46 H-41 M41 -46 H56 V-31 M-56 32 V47 H-41 M41 47 H56 V32'), '#957958', 1.7);
    }
    // Register the arm with the reference pose as the model takes shape.
    const scan = -47 + 95 * built;
    if (built < 1) {
      ctx.save();
      ctx.globalAlpha *= .34;
      robot(0, 0, built);
      ctx.restore();
    }
    ctx.save();
    if (built < 1) {
      ctx.beginPath();
      ctx.rect(-58, -48, 116, scan + 48);
      ctx.clip();
    }
    robot(motion, variant, built);
    ctx.restore();
    if (built > 0 && built < 1) {
      box(-56, scan - 4, 112, 8, 3, '#336abb18');
      box(-56, scan - 1, 112, 2, 1, blue);
    }
  }

  // The same path carries the stationary arrow, the travelling line and its dot.
  function flow(x, y, end, bottom, phase, color) {
    const path = new Path2D();
    const back = bottom > y;
    const r = back ? Math.min(16, (bottom - y) / 2) : 0;
    const size = Math.max(4, 6 * scale);
    const length = Math.abs(end - x) + 2 * (bottom - y) + (Math.PI - 4) * r;
    path.moveTo(x, y);
    if (back) {
      path.arcTo(x, bottom, end, bottom, r);
      path.arcTo(end, bottom, end, y, r);
    }
    path.lineTo(end, y);
    stroke(path, '#a7b1bb', 1.25);
    const head = new Path2D();
    if (back) {
      head.moveTo(end - size * .72, y + size);
      head.lineTo(end, y);
      head.lineTo(end + size * .72, y + size);
    } else {
      head.moveTo(end - size, y - size * .72);
      head.lineTo(end, y);
      head.lineTo(end - size, y + size * .72);
    }
    const active = phase > 0 && phase < 1;
    stroke(head, active ? color : '#83909d', 1.6);
    if (!active) return;
    ctx.save();
    const pos = length * phase;
    const tail = Math.min(54, length * .38);
    ctx.globalAlpha = Math.min(1, phase * 12, (1 - phase) * 12);
    ctx.setLineDash([Math.min(pos, tail), length + 1]);
    ctx.lineDashOffset = Math.min(0, tail - pos);
    stroke(path, color, 2);
    ctx.setLineDash([.01, length + 1]);
    ctx.lineDashOffset = -pos;
    stroke(path, color, 8);
    ctx.restore();
  }

  function paint(t) {
    const next = stages.findLastIndex(([start]) => t >= start);
    const [start, action, description] = stages[next];
    if (stage !== next) {
      stage = next;
      caption.textContent = description;
    }
    const phase = (t - start) / ((stages[next + 1]?.[0] ?? duration) - start);
    const progress = (a, b) => ease((phase - a) / (b - a));
    const still = reduce.matches;
    const coding = action === 'write' || action === 'edit';
    const modeling = action === 'observe' || action === 'build';
    const testing = action === 'test';
    // The scene stays in place while Astra moves from modeling to writing code.
    // On test trials the policy takes Astra's place, with its edit path removed.
    const setup = modeling ? 1 : action === 'write' && !still ? 1 - progress(0, .32) : 0;
    const frozen = testing ? (still ? 1 : progress(0, .17)) : 0;
    const s = scale;
    const left = width * .17, middle = width * .5, right = width - left;
    const y = 12 + 50 * s + 30 * setup;
    const label = y + 50 * s + 14, bottom = height - 20;
    const font = Math.min(15, Math.max(11.5, width / 31));
    ctx.clearRect(0, 0, width, height);
    ctx.globalAlpha = still || !visible ? 1 : ease(t / .22) * ease((duration - t) / .28);
    ctx.lineCap = ctx.lineJoin = 'round';
    ctx.textAlign = 'center';
    ctx.font = '500 ' + font + 'px "Avenir Next", "Helvetica Neue", Arial, sans-serif';

    function layer(opacity, fn) {
      if (opacity <= 0) return;
      ctx.save();
      ctx.globalAlpha *= opacity;
      fn();
      ctx.restore();
    }
    function node(x, title, active, draw) {
      ctx.save();
      ctx.translate(x, y);
      ctx.scale(s, s);
      draw();
      ctx.restore();
      ctx.fillStyle = active ? blue : ink;
      ctx.fillText(title, x, label);
    }
    function arrow(x1, x2, amount, back = false) {
      const yy = back ? label + 12 : y;
      flow(x1, yy, x2, back ? bottom : yy, still ? 0 : amount, back ? green : blue);
    }

    if (testing) {
      // Freeze first. Only commands and readings travel during the test.
      const clock = clamp((phase - .17) / .74) * 2;
      const pulse = clock % 1;
      layer(ease((frozen - .78) / .22), () => {
        arrow(left + 60*s, right - 66*s, pulse);
        arrow(right, left, (2 * pulse) % 1, true);
        ctx.fillStyle = blue;
        ctx.fillText('Commands', middle, y - 10);
        ctx.fillStyle = green;
        ctx.fillText('Sensor readings', middle, bottom - 9);
      });
      node(middle + (left - middle) * frozen, 'Frozen code', false,
        () => policy(1, 2, frozen));
      node(right, 'Simulation', true, () => scene(true, 1, still ? 0 : pulse, 2 + Math.floor(clock)));
      return;
    }

    // Read the reference scene, then build the matching simulated workspace.
    layer(ease((setup - .78) / .22), () => {
      arrow(left + 64*s, middle - 52*s, action === 'observe' ? phase : 0);
      arrow(middle + 52*s, right - 66*s, action === 'build' ? phase : 0);
      node(left, 'Real scene', action === 'observe', () => {
        scene(false, 1, 0, 0);
        if (action === 'observe' && !still) {
          const x = -53 + 106 * progress(0, .92);
          box(x - 4, -44, 8, 88, 3, '#336abb18');
          box(x - 1, -44, 2, 88, 1, blue);
        }
      });
    });
    const running = action === 'run', reviewing = action === 'review';
    const attempts = revisions[next];
    const edit = action === 'edit' ? (still ? 1 : progress(.17, .96)) : 0;
    const write = action === 'write' && !still ? .22 + .78 * progress(.33, .96) : 1;
    layer(ease((.22 - setup) / .22), () => {
      const send = action === 'write' ? clamp((phase - .32) / .68) : phase;
      arrow(left + 53*s, middle - 59*s, coding ? send : 0);
      arrow(middle + 60*s, right - 66*s, running ? phase : 0);
      arrow(right, left, reviewing ? phase : 0, true);
      ctx.fillStyle = reviewing ? green : '#596674';
      ctx.fillText('Trial feedback', middle, bottom - 9);
      node(middle, 'Policy code', coding, () => policy(write, attempts + edit, 0));
    });
    const turn = modeling ? (action === 'observe' ? phase : 1 + phase) : 2 + ease((write - .22) / .78) + attempts + edit;
    node(left + (middle - left) * setup, 'GPT-6.3 Astra', modeling || coding || reviewing,
      () => astra(still ? 0 : turn, modeling || coding || reviewing));
    const built = action === 'observe' ? 0 : action === 'build' && !still ? progress(.13, .93) : 1;
    node(right, 'Simulation', action === 'build' || running,
      () => scene(true, built, running && !still ? phase : 0, attempts));
  }

  function resize() {
    width = canvas.clientWidth;
    scale = Math.min(1, width / 515);
    height = Math.ceil(133 * scale + 81);
    const ratio = Math.min(3, window.devicePixelRatio || 1);
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
    canvas.style.height = height + 'px';
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    paint(time);
  }

  let visible = false, frame = 0, last = 0;
  function tick(now) {
    time = (time + Math.max(0, now - last) / 1000) % duration;
    last = now;
    paint(time);
    frame = requestAnimationFrame(tick);
  }
  function sync() {
    const playing = visible && !document.hidden && !dialog.open;
    if (playing && !frame) {
      last = performance.now();
      frame = requestAnimationFrame(tick);
    } else if (!playing && frame) {
      cancelAnimationFrame(frame);
      frame = 0;
    }
  }
  document.addEventListener('visibilitychange', sync);
  new MutationObserver(sync).observe(dialog, { attributes: true, attributeFilter: ['open'] });
  figure.hidden = false;
  resize();
  new ResizeObserver(resize).observe(figure);
  new IntersectionObserver(([entry]) => {
    visible = entry.intersectionRatio >= .5;
    sync();
  }, {threshold: .5}).observe(figure);
})();
