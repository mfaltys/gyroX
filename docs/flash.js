/* gyroX web flasher - release-hosted firmware via ESP Web Tools.
 * Mirrors the proven scalex flasher pattern: GitHub API for the release
 * list, S3 for the binary parts (GitHub release-asset downloads are not
 * CORS-accessible), and a dynamically generated manifest Blob URL per
 * target+release. esp-web-tools handles the serial transport, chip
 * detection (family mismatch = refused), boot-mode entry, erase and the
 * progress dialog. */

const RELEASES_URL = 'https://api.github.com/repos/mfaltys/gyroX/releases?per_page=30';
const REPO_URL = 'https://github.com/mfaltys/gyroX';
const FIRMWARE_BASE_URL = 'https://unixvoid-builds.s3.amazonaws.com';

/* Three flashable targets. chipFamily drives esp-web-tools' built-in chip
 * guard: selecting Lap Detector while a C3 gyroX is connected refuses to
 * flash with a family-mismatch message. */
const TARGETS = {
  gyrox: {
    name: 'gyroX',
    label: 'gyroX · RC car gyro',
    chipFamily: 'ESP32-C3',
    s3prefix: 'gyrox',
    app: 'gyroX.bin',
  },
  detector: {
    name: 'Lap Detector',
    label: 'Lap Detector',
    chipFamily: 'ESP32-S3',
    s3prefix: 'lap_detector',
    app: 'lap_detector.bin',
  },
  base: {
    name: 'Lap Base Station',
    label: 'Lap Base Station',
    chipFamily: 'ESP32-S3',
    s3prefix: 'lap_base',
    app: 'lap_base.bin',
  },
};

const releaseSelect = document.querySelector('#releaseSelect');
const targetCards = document.querySelector('#targetCards');
const installButton = document.querySelector('#espInstall');
const flashButton = document.querySelector('#flashButton');
const releaseLink = document.querySelector('#releaseLink');
const serialBanner = document.querySelector('#serialBanner');

let releases = [];
let activeRelease = null;
let activeTargetId = 'gyrox';

/* CI names app assets "<appBaseName>-<version>.bin" (e.g. lap_base-v1.0.4.bin) */
function targetAssetName(release, targetId) {
  const t = TARGETS[targetId];
  const base = t.app.replace(/\.bin$/, '');
  return `${base}-${release.tag_name}.bin`;
}

function hasTargetAssets(release, targetId) {
  return (release.assets || []).some(a => a.name === targetAssetName(release, targetId));
}

function targetBaseUrl(release, targetId) {
  return `${FIRMWARE_BASE_URL}/${TARGETS[targetId].s3prefix}/${release.tag_name}`;
}

/* One build per manifest - the selected target only. esp-web-tools matches
 * the build's chipFamily against the connected chip, so a wrong-target
 * selection is refused at flash time. */
function createManifest(release, targetId) {
  const t = TARGETS[targetId];
  const base = targetBaseUrl(release, targetId);
  return URL.createObjectURL(new Blob([JSON.stringify({
    /* name is what esp-web-tools shows in the install dialog - it must
     * reflect the SELECTED target or the dialog misleadingly says
     * "Install gyroX" while flashing detector firmware. */
    name: t.name,
    version: release.tag_name,
    new_install_prompt_erase: true,
    builds: [{
      chipFamily: t.chipFamily,
      parts: [
        { path: base + '/bootloader.bin', offset: 0x0 },
        { path: base + '/partition-table.bin', offset: 0x8000 },
        { path: base + '/' + t.app, offset: 0x10000 },
      ],
    }],
  })], { type: 'application/json' }));
}

function logFlash(msg) {
  const line = document.createElement('div');
  line.textContent = msg;
  line.style.cssText = 'font-size:12px;color:var(--muted);margin:4px 0;';
  document.querySelector('.flasher-panel').appendChild(line);
}

function chooseFirmware() {
  activeRelease = releases[Number(releaseSelect.value)];
  const asset = activeRelease && hasTargetAssets(activeRelease, activeTargetId);
  if (!asset) {
    flashButton.disabled = true;
    return;
  }
  releaseLink.href = activeRelease.html_url || REPO_URL;
  installButton.manifest = createManifest(activeRelease, activeTargetId);
  flashButton.disabled = false;
}

/* Rebuild the release dropdown for the selected target - releases without
 * that target's assets (pre-flasher releases) are hidden. */
function populateReleases() {
  const usable = releases.filter(r => hasTargetAssets(r, activeTargetId));
  if (!usable.length) {
    activeRelease = null;
    flashButton.disabled = true;
    releaseSelect.disabled = true;
    releaseSelect.replaceChildren(new Option('No releases with ' + TARGETS[activeTargetId].label + ' firmware yet'));
    return;
  }
  releaseSelect.disabled = false;
  releaseSelect.replaceChildren(...usable.map(r => {
    const idx = releases.indexOf(r);
    return new Option(`${r.tag_name}  /  ${new Date(r.published_at).toLocaleDateString()}`, idx);
  }));
  activeRelease = usable[0];
  releaseSelect.value = String(releases.indexOf(activeRelease));
  chooseFirmware();
}

function selectTarget(id) {
  activeTargetId = id;
  [...targetCards.children].forEach(card => {
    card.classList.toggle('active', card.dataset.target === id);
  });
  populateReleases();
}

async function loadReleases() {
  try {
    const response = await fetch(RELEASES_URL, { headers: { Accept: 'application/vnd.github+json' } });
    if (!response.ok) throw new Error(`GitHub returned ${response.status}`);
    releases = (await response.json())
      .filter(r => !r.draft && !r.prerelease)
      .sort((a, b) => {
        const va = a.tag_name.match(/^v?(\d+)\.(\d+)\.(\d+)/);
        const vb = b.tag_name.match(/^v?(\d+)\.(\d+)\.(\d+)/);
        if (va && vb) {
          for (let i = 1; i <= 3; i += 1) {
            const d = Number(vb[i]) - Number(va[i]);
            if (d) return d;
          }
        }
        return new Date(b.published_at) - new Date(a.published_at);
      });
    if (!releases.length) throw new Error('No releases found');
    populateReleases();
  } catch (error) {
    releaseSelect.replaceChildren(new Option('Unable to load releases'));
    logFlash('Release list failed: ' + error.message);
  }
}

/* Build the target cards from the TARGETS map */
Object.keys(TARGETS).forEach(id => {
  const t = TARGETS[id];
  const card = document.createElement('label');
  card.className = 'target-card' + (id === activeTargetId ? ' active' : '');
  card.dataset.target = id;
  card.innerHTML =
    '<input type="radio" name="flashTarget" ' + (id === activeTargetId ? 'checked' : '') + '>' +
    '<span><span class="t-name">' + t.label + '</span><br>' +
    '<span class="t-chip">' + t.chipFamily + ' · s3/' + t.s3prefix + '</span></span>' +
    '<span class="t-dot"></span>';
  card.querySelector('input').addEventListener('change', () => selectTarget(id));
  targetCards.appendChild(card);
});

releaseSelect.addEventListener('change', chooseFirmware);

/* Compatibility: Web Serial is desktop Chrome/Edge only */
if (!('serial' in navigator)) {
  serialBanner.classList.add('show');
  flashButton.disabled = true;
}

loadReleases();