/* 跟随小车控制台 Service Worker
   作用：1) 满足 Chrome/Edge 的 PWA 可安装条件（需带 fetch 处理的 SW）
         2) 壳资源离线缓存，页面走网络优先保证每次拿到新版 */
const V = 'follow-cart-shell-v5';
const SHELL = [
  './',
  './console.html',
  './ble.html',
  './test.html',
  './manifest.webmanifest',
  './icons/favicon.ico',
  './icons/apple-touch-icon.png',
  './icons/icon-192.png',
  './icons/icon-512.png',
  './vendor/mqtt.min.js'
];

self.addEventListener('install', (e) => {
  e.waitUntil(
    caches.open(V).then((c) =>
      Promise.allSettled(SHELL.map((u) => c.add(u)))
    ).then(() => self.skipWaiting())
  );
});

self.addEventListener('activate', (e) => {
  e.waitUntil(
    caches.keys().then((ks) =>
      Promise.all(ks.filter((k) => k !== V).map((k) => caches.delete(k)))
    ).then(() => self.clients.claim())
  );
});

self.addEventListener('fetch', (e) => {
  const req = e.request;
  if (req.method !== 'GET') return;
  const url = new URL(req.url);
  if (url.origin !== self.location.origin) return;   /* broker / CDN 不接管 */

  /* 页面：网络优先，断网才回缓存。
     no-store 是关键：GitHub Pages 给 HTML 的 max-age 是 600s，走普通 fetch 会拿到
     十分钟内的旧页面（改完推送后打开还是老版，就是这个原因）。这里强制绕过 HTTP 缓存。 */
  if (req.mode === 'navigate') {
    e.respondWith(
      fetch(new Request(req.url, {cache: 'no-store', credentials: 'same-origin'}))
      .then((res) => {
        const copy = res.clone();
        caches.open(V).then((c) => c.put(req, copy));
        return res;
      }).catch(() => caches.match(req).then((r) => r || caches.match('./console.html')))
    );
    return;
  }

  /* 静态资源：缓存优先，后台回源更新 */
  e.respondWith(
    caches.match(req).then((hit) => {
      const net = fetch(req).then((res) => {
        if (res && res.status === 200) {
          const copy = res.clone();
          caches.open(V).then((c) => c.put(req, copy));
        }
        return res;
      }).catch(() => hit);
      return hit || net;
    })
  );
});