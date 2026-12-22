import L from 'leaflet';
import 'leaflet/dist/leaflet.css';
import { useEffect, useRef, useState } from 'react';

import { isConfirmed, survivorLabel, survivorLook, survivorText } from './gcs.js';

const TRAIL_STEP_M = 2;

/** Metres from the origin to [lat, lon], the same formula as shared/geo.py. */
function gpsOf([lat0, lon0]) {
  const a = 6378137;
  const e2 = 0.0066943799901413165;
  const sin = Math.sin((lat0 * Math.PI) / 180);
  const w = Math.sqrt(1 - e2 * sin * sin);
  const north = (a * (1 - e2)) / w ** 3;
  const east = (a / w) * Math.cos((lat0 * Math.PI) / 180);
  return ([x, y]) => [lat0 + ((y / north) * 180) / Math.PI, lon0 + ((x / east) * 180) / Math.PI];
}

/** The ground one strip covers, as wide as the distance between strips. */
function swath({ start: [x1, y1], end: [x2, y2] }, width) {
  const length = Math.hypot(x2 - x1, y2 - y1);
  if (!length) return [[x1, y1], [x1, y1], [x1, y1], [x1, y1]];
  const [sx, sy] = [(-(y2 - y1) / length) * (width / 2), ((x2 - x1) / length) * (width / 2)];
  return [[x1 + sx, y1 + sy], [x2 + sx, y2 + sy], [x2 - sx, y2 - sy], [x1 - sx, y1 - sy]];
}

/** Compact minimalist marker: circle for quad, double ring for carrier. */
function droneIcon(d, role) {
  const ring = role !== 'scout' ? '<circle class="outer" cx="18" cy="18" r="15" />' : '';
  return L.divIcon({
    className: `drone-mark drone-${d}`, iconSize: [36, 36], iconAnchor: [18, 18],
    html: `<svg viewBox="0 0 36 36">${ring}<circle class="body" cx="18" cy="18" r="11" /><text x="18" y="22">${d}</text></svg>`,
  });
}

export default function Map({ snap }) {
  const box = useRef(null);
  const map = useRef(null);
  const layers = useRef(null);
  const trails = useRef({});
  const fitted = useRef('');
  const [about, setAbout] = useState(null);
  const [noImages, setNoImages] = useState(false);

  const { plan, setup } = snap;
  const ring = setup.boundary_gps ?? (plan ? plan.boundary.map(gpsOf(plan.origin)) : null);

  useEffect(() => {
    fetch('/api/map').then((r) => r.json()).then(setAbout);
  }, []);

  useEffect(() => {
    if (!about) return undefined;
    const m = L.map(box.current, { zoomControl: false, attributionControl: false, zoomSnap: 0.25, maxZoom: about.max_zoom + 2 });
    L.control.zoom({ position: 'bottomright' }).addTo(m);
    L.control.scale({ imperial: false, position: 'bottomright', maxWidth: 140 }).addTo(m);
    L.control.attribution({ prefix: false, position: 'bottomleft' }).addTo(m);
    L.tileLayer('/tiles/{z}/{x}/{y}', { maxNativeZoom: about.max_zoom, maxZoom: about.max_zoom + 2, attribution: about.attribution })
      .on('tileerror', () => setNoImages(true)).on('tileload', () => setNoImages(false)).addTo(m);
    layers.current = L.layerGroup().addTo(m);
    map.current = m;
    const resize = new ResizeObserver(() => m.invalidateSize());
    resize.observe(box.current);
    return () => {
      resize.disconnect();
      m.remove();
      map.current = null;
      fitted.current = '';
    };
  }, [about]);

  // Cache satellite tiles for offline use when a new boundary is loaded.
  useEffect(() => {
    const key = JSON.stringify(ring);
    if (!map.current || !about || !ring || fitted.current === key) return;
    fitted.current = key;
    const bounds = L.latLngBounds(ring);
    map.current.fitBounds(bounds, { paddingTopLeft: [44, 44], paddingBottomRight: [44, 80] });
    const urls = [];
    for (let z = about.min_zoom; z <= about.max_zoom; z += 1) {
      const [a, b] = [bounds.getNorthWest(), bounds.getSouthEast()].map((p) => map.current.project(p, z).divideBy(256).floor());
      for (let x = a.x; x <= b.x; x += 1) for (let y = a.y; y <= b.y; y += 1) urls.push(`/tiles/${z}/${x}/${y}`);
    }
    // One at a time: ~150 at once filled the browser's 6 connections to the GCS and the state requests timed out
    (async () => {
      for (const url of urls) {
        if (fitted.current !== key) return; // another boundary, or the map was closed
        await fetch(url).catch(() => {});
      }
    })();
  }, [about, ring]);

  useEffect(() => {
    if (!map.current || !ring) return;
    const group = layers.current.clearLayers();
    const add = (layer, tip) => (tip ? layer.bindTooltip(tip) : layer).addTo(group);
    add(L.polygon(ring, { className: 'area', interactive: false }));
    if (!plan) return;
    const gps = gpsOf(plan.origin);
    const line = (points) => points.map(gps);

    plan.strips.forEach((s) => {
      const live = snap.strips[s.number];
      const status = live ? live.status : 'Waiting';
      if (status === 'Done' || status === 'NotCovered') {
        add(L.polygon(line(swath(s, plan.settings.strip_spacing_m)), { className: `swath swath-${status}` }),
          status === 'Done' ? `Strip ${s.number} searched` : `Strip ${s.number} incomplete`);
      } else {
        add(L.polyline(line([s.start, s.end]), { className: `strip strip-${status} ${live?.owner ? `drone-${live.owner}` : ''}` }), `Strip ${s.number}`);
      }
    });
    add(L.polygon(line(plan.fence), { className: 'fence', interactive: false }));
    add(L.circle(plan.origin, { radius: plan.settings.pad_clear_m, className: 'pad' }), 'Pad');

    Object.entries(snap.drones).forEach(([d, r]) => {
      if (r.x == null) return;
      const trail = (trails.current[d] ??= []);
      const last = trail.at(-1);
      if (!last || Math.hypot(last[0] - r.x, last[1] - r.y) > TRAIL_STEP_M) trail.push([r.x, r.y]);
      add(L.polyline(line(trail), { className: `trail drone-${d}`, interactive: false }));
    });
    const x8Id = Object.keys(setup.drones).find((d) => setup.drones[d].role !== 'scout');
    const x8 = x8Id ? snap.drones[x8Id] : null;
    if (x8) {
      // Always there: the way it flies now or would fly next, then thinner everyone who waits for a later trip
      const places = (ids) => ids.map((id) => snap.survivors[id]).filter(Boolean).map((s) => [s.x, s.y]);
      const now = places(snap.x8_route.now);
      const later = places(snap.x8_route.later);
      const from = x8.x != null ? [x8.x, x8.y] : [0, 0];
      const home = plan.waiting[x8Id];
      const draw = (points, look) => points.length > 1
        && add(L.polyline(line(points), { className: `route ${look} drone-${x8Id}`, interactive: false }));
      if (now.length || x8.armed) draw([from, ...now, home], 'now');
      if (later.length) draw([now.at(-1) ?? [0, 0], ...later], 'later');
    }
    Object.values(snap.survivors).forEach((s) => {
      const look = survivorLook(s);
      const label = survivorLabel(s);
      const mark = isConfirmed(s) && s.node ? Number(s.node) : s.rejected ? '×' : '?';
      const icon = L.divIcon({
        className: `survivor-mark ${look}`, iconSize: [26, 26], iconAnchor: [13, 13],
        html: `<span>${mark}</span>`,
      });
      add(L.marker(gps([s.x, s.y]), { icon }), `${label}: ${survivorText(s, snap.started_at)}`);
    });
    Object.entries(snap.drones).forEach(([d, r]) => {
      if (r.x != null) add(L.marker(gps([r.x, r.y]), { icon: droneIcon(d, plan.drones[d].role), zIndexOffset: 1000 }), plan.drones[d].name);
    });
  }, [about, snap, plan, ring]);

  return (
    <div className="map">
      <div ref={box} className="map-box" />
      {!ring && <p className="map-note">Load a KML boundary to display the area.</p>}
      {ring && noImages && <p className="map-note top">Offline map: no cached imagery for this location.</p>}
    </div>
  );
}
