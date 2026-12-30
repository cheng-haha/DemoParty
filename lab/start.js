const launch = document.querySelector('#launch');
const loading = document.querySelector('#loading');
launch.onclick = async () => {
  launch.disabled = true;
  loading.textContent = 'Loading MuJoCo, Python and OpenCV…';
  try {
    const {start} = await import('./world.js');
    await start();
    document.querySelector('#intro').hidden = true;
    document.querySelector('#bench').hidden = false;
    document.querySelector('#bench').scrollIntoView({block:'center',behavior:'smooth'});
  } catch (error) {
    console.error(error);
    loading.textContent = 'The simulation cannot start. Check WebGL 2 and access to jsDelivr, or watch the replays below.';
    launch.textContent = 'Reload';
    launch.onclick = () => location.reload();
    launch.disabled = false;
  }
};
