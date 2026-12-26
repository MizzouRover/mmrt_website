// Counts one visit per browser session with its approximate city, for the private Reach tab of the team's game data sheet.
// The city comes from a lookup service (geojs.io) that sees the visitor's IP address, as any website does. The address itself is not kept or passed on.
// Nothing is sent from a local copy, or when the browser asks not to be tracked.
(async () => {
  const to = document.currentScript.dataset.to, n = navigator;
  if (!to || !/^(www\.)?mizzourover\.com$/.test(location.hostname) || n.globalPrivacyControl || n.doNotTrack == '1' || n.webdriver) return;
  try {
    if (sessionStorage.getItem('counted')) return; sessionStorage.setItem('counted', '1');
    let g = {}; try { g = await (await fetch('https://get.geojs.io/v1/ip/geo.json', { credentials: 'omit', referrerPolicy: 'no-referrer', signal: AbortSignal.timeout(6000) })).json(); } catch { }
    n.sendBeacon(to, new Blob([JSON.stringify({ ev: 'visit', page: location.pathname, touch: matchMedia('(pointer: coarse)').matches, city: g.city, region: g.region, country: g.country })], { type: 'text/plain' }));
  } catch { }
})();
