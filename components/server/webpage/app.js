// When the device serves this page (SoftAP 192.168.111.1 or its home-network
// IP), talk to whichever address it was opened from. Only a locally opened
// copy (file://) falls back to the Orio SoftAP ("Orio-Setup") default address.
const SERVED_BY_DEVICE = location.protocol.startsWith("http");
let API_URL = SERVED_BY_DEVICE ? location.origin : "http://192.168.111.1";

// Inline the icon sprite (icons.svg) into the DOM so <use href="#icon-..."> works.
fetch("icons.svg")
  .then(res => res.text())
  .then(svg => { document.getElementById("icon-sprite-container").innerHTML = svg; })
  .catch(e => console.error("Failed to load icon sprite:", e));

/** Renders a check/x icon + message as HTML, for status lines that report success/failure. */
function statusIcon(ok, message) {
  const icon = ok ? "icon-check" : "icon-x";
  return `<svg class="icon"><use href="#${icon}"></use></svg>${message}`;
}


// OTA elements
const fileInput = document.getElementById("selected_file");
const btnUpdate = document.getElementById("btnUpdate");
const fileInfo = document.getElementById("file_info");
const otaStatus = document.getElementById("ota_update_status");

// Network elements
const btnSaveNetwork = document.getElementById("btnSaveNetwork");
const ssidInput = document.getElementById("ssid");
const passwordInput = document.getElementById("password");
const networkStatus = document.getElementById("network_status");

// Wake word elements
const btnSaveWakeWord = document.getElementById("btnSaveWakeWord");
const wakewordStatus = document.getElementById("wakeword_status");
const engineRadios = document.getElementsByName("wakeword_engine");
const thresholdSlider = document.getElementById("thresholdSlider");
const thresholdValue = document.getElementById("thresholdValue");
const thresholdStatus = document.getElementById("threshold_status");

// Debug elements
const btnSelftest = document.getElementById("btnSelftest");
const selftestResult = document.getElementById("selftest_result");
const recordDuration = document.getElementById("recordDuration");
const btnRecord = document.getElementById("btnRecord");
const recordStatus = document.getElementById("record_status");
const recordingPlayer = document.getElementById("recordingPlayer");
const btnPlayOnDevice = document.getElementById("btnPlayOnDevice");
const wavFileInput = document.getElementById("wavFileInput");
const btnPlayWav = document.getElementById("btnPlayWav");
const playWavStatus = document.getElementById("play_wav_status");
const btnSendPrompt = document.getElementById("btnSendPrompt");
const promptStatus = document.getElementById("prompt_status");
const promptResponsePlayer = document.getElementById("promptResponsePlayer");
const volumeSlider = document.getElementById("volumeSlider");
const volumeValue = document.getElementById("volumeValue");
const volumeStatus = document.getElementById("volume_status");

const otaProgress = document.getElementById("ota_progress");

function updateProgress(event) {
  if (event.lengthComputable) {
    const percent = Math.round((event.loaded / event.total) * 100);
    otaProgress.style.display = "block";
    otaProgress.value = percent;

    otaStatus.textContent = `Wysyłanie pliku... ${percent}%`;

    if (percent === 100) {
      otaStatus.textContent = "Upload zakończony. Trwa weryfikacja...";
    }

    getUpdateStatus();
  }
}


// ===== TABS =====
document.querySelectorAll(".tab-btn").forEach(btn => {
  btn.addEventListener("click", () => {
    document.querySelectorAll(".tab").forEach(tab => tab.classList.remove("active"));
    document.querySelectorAll(".tab-btn").forEach(b => b.classList.remove("active"));
    document.getElementById(btn.dataset.tab).classList.add("active");
    btn.classList.add("active");
    loadTabData(btn.dataset.tab);
  });
});

// Fill a tab's fields from the device whenever the tab is opened
function loadTabData(tab) {
  if (tab === "network") loadNetworkConfig();
  else if (tab === "wakeword") loadWakeWordConfig();
  else if (tab === "debug") loadVolume();
}


// ===== OTA UPDATE =====
let seconds=null, otaTimerVar=null;

fileInput.addEventListener("change", () => {
  if(fileInput.files.length>0){
    const file = fileInput.files[0];
    fileInfo.innerHTML = `<h4>Plik: ${file.name}<br>Rozmiar: ${file.size} bajtów</h4>`;
  }
});

btnUpdate.addEventListener("click", ()=>{
  if(fileInput.files.length===0){ alert("Wybierz plik najpierw"); return; }
  const file = fileInput.files[0];
  const formData = new FormData();
  formData.set("file", file, file.name);

  otaStatus.textContent = `Uploading ${file.name}, Firmware Update in Progress...`;
  const xhr = new XMLHttpRequest();
  xhr.upload.addEventListener("progress", updateProgress);
  xhr.open("POST", `${API_URL}/api/OTA/update`);
  xhr.responseType="blob";
  xhr.send(formData);
});


function getUpdateStatus(){
  const xhr = new XMLHttpRequest();
  xhr.open("POST", `${API_URL}/api/OTA/status`);

  xhr.onload = () => {
    if (xhr.status === 200) {
      const resp = JSON.parse(xhr.responseText);

      if (resp.ota_update_status === 1) {
        seconds = 10;
        otaRebootTimer();
      }
      else if (resp.ota_update_status === -1) {
        otaStatus.textContent = "!!! Upload Error !!!";
      }
    }
  };

  xhr.send("ota_update_status");
}


function otaRebootTimer(){
  otaProgress.style.display = "none"; 
  otaStatus.textContent=`OTA Firmware Update Complete. Rebooting in: ${seconds}`;
  if(--seconds===0){ clearTimeout(otaTimerVar); window.location.reload(); }
  else{ otaTimerVar=setTimeout(otaRebootTimer,1000); }
}

// ===== NETWORK CONFIG =====
const staIpContainer = document.createElement("div"); // container for STA IP
staIpContainer.id = "sta-ip-container";
staIpContainer.style.marginBottom = "10px"; // optional styling
const networkSection = document.querySelector(".network-section");
networkSection.prepend(staIpContainer); // add at the top


async function loadNetworkConfig() {
  try{
    const res = await fetch(`${API_URL}/api/config/network`);
    if(res.ok){
      const data = await res.json();
      ssidInput.value=data.ssid||"";
      passwordInput.value=data.password||"";
      networkStatus.innerHTML = "";
    } else networkStatus.innerHTML = statusIcon(false, "Błąd pobrania zapisanej konfiguracji");
  } catch(e){ networkStatus.innerHTML = statusIcon(false, "Błąd pobrania zapisanej konfiguracji"); console.error(e); }
}

btnSaveNetwork.addEventListener("click", async ()=>{
  const ssid = ssidInput.value;
  const password = passwordInput.value;
  try{
    const res = await fetch(`${API_URL}/api/config/network`, {
      method:"POST",
      headers:{ "Content-Type":"application/json" },
      body: JSON.stringify({ssid,password})
    });
    if(res.ok) networkStatus.innerHTML = statusIcon(true, "Zapisano");
    else networkStatus.innerHTML = statusIcon(false, "Błąd zapisu");
  } catch(e){ networkStatus.innerHTML = statusIcon(false, "Błąd zapisu"); console.error(e); }
});


// ===== WAKE WORD CONFIG =====
async function loadWakeWordConfig() {
  try {
    const res = await fetch(`${API_URL}/api/config/wakeword`);
    if (res.ok) {
      const data = await res.json();
      for (const r of engineRadios) { r.checked = (Number(r.value) === data.engine); }
      wakewordStatus.innerHTML = "";
    } else wakewordStatus.innerHTML = statusIcon(false, "Błąd pobrania bieżącego silnika");
  } catch (e) { wakewordStatus.innerHTML = statusIcon(false, "Błąd pobrania bieżącego silnika"); console.error(e); }
  loadThreshold();
}

async function loadThreshold() {
  try {
    const res = await fetch(`${API_URL}/api/config/wakeword/threshold`);
    if (!res.ok) { thresholdStatus.innerHTML = statusIcon(false, "Błąd pobrania progu"); return; }
    const data = await res.json();
    thresholdSlider.min = data.min;
    thresholdSlider.max = data.max;
    thresholdSlider.value = data.threshold;
    thresholdValue.textContent = Number(data.threshold).toFixed(2);
    thresholdStatus.innerHTML = "";
  } catch (e) { thresholdStatus.innerHTML = statusIcon(false, "Błąd pobrania progu"); console.error(e); }
}

thresholdSlider.addEventListener("input", () => { thresholdValue.textContent = Number(thresholdSlider.value).toFixed(2); });

// "change" fires on release, so dragging does not flood the device with requests
thresholdSlider.addEventListener("change", async () => {
  try {
    const res = await fetch(`${API_URL}/api/config/wakeword/threshold`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ threshold: Number(thresholdSlider.value) })
    });
    thresholdStatus.innerHTML = res.ok
      ? statusIcon(true, `Próg ustawiony na ${Number(thresholdSlider.value).toFixed(2)} (zapisany)`)
      : statusIcon(false, "Błąd ustawiania progu");
  } catch (e) { thresholdStatus.innerHTML = statusIcon(false, "Błąd połączenia"); console.error(e); }
});

btnSaveWakeWord.addEventListener("click", async () => {
  const selected = Array.from(engineRadios).find(r => r.checked);
  if (!selected) { wakewordStatus.innerHTML = statusIcon(false, "Wybierz silnik"); return; }
  if (!confirm("Urządzenie zostanie zrestartowane. Kontynuować?")) return;

  try {
    const res = await fetch(`${API_URL}/api/config/wakeword`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ engine: Number(selected.value) })
    });
    if (res.ok) wakewordStatus.innerHTML = statusIcon(true, "Zapisano, restart urządzenia...");
    else wakewordStatus.innerHTML = statusIcon(false, "Błąd zapisu");
  } catch (e) { wakewordStatus.innerHTML = statusIcon(false, "Błąd zapisu"); console.error(e); }
});


// ===== DEBUG TAB =====

btnSelftest.addEventListener("click", async () => {
  selftestResult.textContent = "Testowanie...";
  try {
    const res = await fetch(`${API_URL}/api/debug/selftest`, { method: "POST" });
    if (!res.ok) { selftestResult.innerHTML = statusIcon(false, "Błąd testu"); return; }
    const data = await res.json();
    const line = (name, chip) => statusIcon(chip.i2c_ack, `${name} (I2C ACK: ${chip.i2c_ack})`);
    selftestResult.innerHTML = [
      line("ES8311 (głośnik)", data.es8311),
      line("ES7210 (mikrofon)", data.es7210),
      line("TCA9555 (wzmacniacz)", data.tca9555),
    ].join("<br>");
  } catch (e) { selftestResult.innerHTML = statusIcon(false, "Błąd testu"); console.error(e); }
});

let recordPollTimer = null;

btnRecord.addEventListener("click", async () => {
  recordStatus.textContent = "Startowanie nagrania...";
  try {
    const res = await fetch(`${API_URL}/api/debug/record`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ duration_ms: Number(recordDuration.value) })
    });
    if (res.status === 409) { recordStatus.innerHTML = statusIcon(false, "Zajęte - urządzenie już nagrywa lub FSM jest aktywny"); return; }
    if (!res.ok) { recordStatus.innerHTML = statusIcon(false, "Błąd startu nagrania"); return; }

    recordStatus.textContent = "Nagrywanie...";
    if (recordPollTimer) clearInterval(recordPollTimer);
    recordPollTimer = setInterval(async () => {
      try {
        const statusRes = await fetch(`${API_URL}/api/debug/record/status`);
        const statusData = await statusRes.json();
        if (statusData.state === "idle") {
          clearInterval(recordPollTimer);
          recordPollTimer = null;
          recordStatus.textContent = "Nagranie zakończone, pobieranie...";
          const wavRes = await fetch(`${API_URL}/api/debug/recording`);
          if (wavRes.ok) {
            const blob = await wavRes.blob();
            recordingPlayer.src = URL.createObjectURL(blob);
            recordStatus.innerHTML = statusIcon(true, "Nagranie gotowe");
          }
        }
      } catch (e) { console.error(e); }
    }, 500);
  } catch (e) { recordStatus.innerHTML = statusIcon(false, "Błąd startu nagrania"); console.error(e); }
});

btnPlayOnDevice.addEventListener("click", async () => {
  try {
    const res = await fetch(`${API_URL}/api/debug/play_recording`, { method: "POST" });
    recordStatus.innerHTML = res.ok
      ? `<svg class="icon"><use href="#icon-volume"></use></svg>Odtwarzanie przez głośnik ESP32...`
      : statusIcon(false, "Brak nagrania do odtworzenia");
  } catch (e) { recordStatus.innerHTML = statusIcon(false, "Błąd odtwarzania"); console.error(e); }
});

btnPlayWav.addEventListener("click", () => {
  if (wavFileInput.files.length === 0) { playWavStatus.innerHTML = statusIcon(false, "Wybierz plik WAV najpierw"); return; }
  const file = wavFileInput.files[0];

  playWavStatus.textContent = "Wysyłanie...";
  const xhr = new XMLHttpRequest();
  xhr.open("POST", `${API_URL}/api/debug/play_wav`);
  xhr.onload = () => {
    if (xhr.status === 200) {
      playWavStatus.innerHTML = `<svg class="icon"><use href="#icon-volume"></use></svg>Odtwarzanie przez głośnik ESP32...`;
    } else {
      playWavStatus.innerHTML = statusIcon(false, `Błąd: ${xhr.responseText || xhr.status}`);
    }
  };
  xhr.onerror = () => { playWavStatus.innerHTML = statusIcon(false, "Błąd wysyłania"); };
  xhr.send(file);
});

async function loadVolume() {
  try {
    const res = await fetch(`${API_URL}/api/debug/volume`);
    if (!res.ok) return;
    const data = await res.json();
    volumeSlider.value = data.volume;
    volumeValue.textContent = data.volume;
  } catch (e) { console.error(e); }
}

volumeSlider.addEventListener("input", () => { volumeValue.textContent = volumeSlider.value; });

// "change" fires on release, so dragging does not flood the device with requests
volumeSlider.addEventListener("change", async () => {
  try {
    const res = await fetch(`${API_URL}/api/debug/volume`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ volume: Number(volumeSlider.value) })
    });
    volumeStatus.innerHTML = res.ok
      ? statusIcon(true, `Głośność ustawiona na ${volumeSlider.value}% (zapisana)`)
      : statusIcon(false, "Błąd ustawiania głośności");
  } catch (e) { volumeStatus.innerHTML = statusIcon(false, "Błąd połączenia"); console.error(e); }
});

let promptPollTimer = null;

btnSendPrompt.addEventListener("click", async () => {
  promptStatus.textContent = "Wysyłanie do backendu...";
  try {
    const res = await fetch(`${API_URL}/api/debug/send_prompt`, { method: "POST" });
    if (!res.ok) { promptStatus.innerHTML = statusIcon(false, "Brak nagrania do wysłania, nagraj najpierw"); return; }

    if (promptPollTimer) clearInterval(promptPollTimer);
    promptPollTimer = setInterval(async () => {
      try {
        const statusRes = await fetch(`${API_URL}/api/debug/send_prompt/status`);
        const statusData = await statusRes.json();
        if (statusData.state === "done") {
          clearInterval(promptPollTimer);
          promptPollTimer = null;
          const wavRes = await fetch(`${API_URL}/api/debug/prompt_response`);
          if (wavRes.ok) {
            const blob = await wavRes.blob();
            promptResponsePlayer.src = URL.createObjectURL(blob);
            promptStatus.innerHTML = statusIcon(true, "Odpowiedź backendu gotowa");
          }
        } else if (statusData.state === "error") {
          clearInterval(promptPollTimer);
          promptPollTimer = null;
          promptStatus.innerHTML = statusIcon(false, "Błąd odpowiedzi backendu");
        }
      } catch (e) { console.error(e); }
    }, 500);
  } catch (e) { promptStatus.innerHTML = statusIcon(false, "Błąd wysyłania"); console.error(e); }
});


async function updateStaIpLink() {
  // Only show the STA IP link while we're browsing via the Orio SoftAP.
  if (API_URL === "http://192.168.111.1") {
    try {
      const res = await fetch(`${API_URL}/api/config/ip_addr`);
      if (res.ok) {
        const data = await res.json();
        if (data.ip && data.ip !== "0.0.0.0") {
          staIpContainer.innerHTML = `
            <label>Adres IP urządzenia w sieci domowej: </label>
            <a href="http://${data.ip}" target="_blank">${data.ip}</a>
          `;
          return;
        }
      }
      staIpContainer.textContent = "Urządzenie nie jest jeszcze połączone z siecią domową";
    } catch (e) {
      staIpContainer.textContent = "";
      console.error(e);
    }
  } else {
    // Hide if we're not on the SoftAP.
    staIpContainer.innerHTML = "";
  }
}

// Run on startup
updateStaIpLink();

// ===== OPTIONAL FALLBACK: STA DISCOVERY ON THE ORIO HOME SUBNET =====
// NOTE (PoC): only useful for a headless device (no display / no serial
// access) whose STA IP is unknown. If Orio ships with a display showing its
// current IP, this fallback can be removed entirely.
async function discoverStaApiUrl() {
  const subnets = [
    // Restricted to the Orio SoftAP's own /24 (192.168.111.x) - adjust if the
    // Orio SoftAP default IP (WIFI_AP_IP in wifi_app.h) is ever changed.
    { base: "192.168.0.", start: 2, end: 254 }
  ];
  const timeout = 600;
  const batchSize = 50;
  const retryDelay = 300;

  console.log("Starting Orio STA discovery fallback...");

  async function probeIp(testIp) {
    try {
      const controller = new AbortController();
      const timer = setTimeout(() => controller.abort(), timeout);

      const res = await fetch(`http://${testIp}/api/config/ip_addr`, {
        signal: controller.signal
      }).catch(() => null);

      clearTimeout(timer);

      if (res && res.ok) {
        const data = await res.json().catch(() => null);
        if (data && data.ip && data.ip !== "0.0.0.0") {
          return testIp;
        }
      }
    } catch (e) {}
    return null;
  }

  // run until found
  while (true) {
    for (const subnet of subnets) {
      console.log("Scanning subnet...");

      for (let start = subnet.start; start <= subnet.end; start += batchSize) {
        const batch = [];

        for (let i = start; i < start + batchSize && i <= subnet.end; i++) {
          batch.push(probeIp(`${subnet.base}${i}`));
        }

        const results = await Promise.all(batch);
        const hit = results.find(ip => ip !== null);

        if (hit) {
          console.log("FOUND STA device at:", hit);
          API_URL = `http://${hit}`;
          return hit;    // END – device found
        }
      }
    }

    console.log("Not found — retrying...");
    await new Promise(r => setTimeout(r, retryDelay));
  }
}


// Only needed when the device address is unknown (page opened from a local
// file); when served by the device, API_URL already points at it, and a
// background rescan would race with / redirect the tab loads below.
if (!SERVED_BY_DEVICE) discoverStaApiUrl();


// ===== INITIAL LOAD =====
// The active tab's click handler never fires on page load, so fill it here
loadTabData(document.querySelector(".tab-btn.active").dataset.tab);
