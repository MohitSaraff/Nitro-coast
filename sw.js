/* NITRO COAST service worker: instant repeat visits and offline play.
   Change VERSION whenever you deploy new models, engine files or artwork, so players get them. */
const VERSION = 'nitro-coast-v2';
const CORE = ['./', './index.html', './manifest.webmanifest', './js/world.js', './js/world-worker.js', './js/city.js', './js/physics.js', './js/cars.js', './music/playlist.js', './vendor/three/three.module.min.js', './fonts/barlow-condensed-latin-900-italic.woff2', './icons/icon-192.png', './boot.jpg'];

self.addEventListener('install', (e) => e.waitUntil(caches.open(VERSION).then((c) => c.addAll(CORE)).then(() => self.skipWaiting())));
self.addEventListener('activate', (e) => e.waitUntil(caches.keys().then((ks) => Promise.all(ks.filter((k) => k !== VERSION).map((k) => caches.delete(k)))).then(() => self.clients.claim())));

const save = async (req, res) => { if (res.status === 200 && res.type === 'basic') { try { await (await caches.open(VERSION)).put(req, res.clone()); } catch (e) { /* storage is full: play on without caching */ } } return res; };
const cacheFirst = async (req) => (await caches.match(req, { ignoreVary: true })) || save(req, await fetch(req));
const networkFirst = async (req, fallback) => { try { return await save(req, await fetch(req)); } catch (e) { return (await caches.match(req, { ignoreSearch: true })) || (fallback && (await caches.match(fallback))) || Response.error(); } };

self.addEventListener('fetch', (e) => {
  const req = e.request, url = new URL(req.url); if (req.method !== 'GET' || url.origin !== location.origin) return;
  if (req.headers.has('range') || /\.(mp3|m4a|aac|ogg|opus|wav|flac)$/i.test(url.pathname) || url.pathname.endsWith('/models/assets.js')) return; // songs are streamed, never stored
  if (req.mode === 'navigate') { e.respondWith(networkFirst(req, './index.html')); return; }
  if (/\/(models|vendor|fonts|icons|art)\//.test(url.pathname) || url.pathname.endsWith('/boot.jpg')) e.respondWith(cacheFirst(req));
  else if (/\.(js|webmanifest)$/.test(url.pathname)) e.respondWith(networkFirst(req)); // game code always matches the page
});
