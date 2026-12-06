const { chromium } = require('playwright');
(async () => {
  const [,, svg, png, w] = process.argv;
  const b = await chromium.launch(); const p = await b.newPage({ viewport: { width: +(w||1400), height: 1000 } });
  await p.goto('file://' + svg); const el = await p.$('svg');
  await p.evaluate(() => { const s = document.querySelector('svg'); s.style.background = 'white'; s.setAttribute('width', window.innerWidth); s.removeAttribute('height'); });
  await (await p.$('svg')).screenshot({ path: png }); await b.close();
})();
