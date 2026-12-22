// Draws the scene with WebGL 2: sun, shadows, grass, sky, trees. No libraries and nothing to download.
// Without a graphics card the browser draws this on the processor, so that case gets cheaper settings (this.soft).
(function () {
const K = globalThis.Kestrel = globalThis.Kestrel || {}, { qrot, clamp } = K;
const unit = v => { const l = Math.hypot(...v) || 1; return v.map(x => x / l); }, dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2], cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const SUN = unit([-0.42, -0.72, -0.64]);  // towards the sun (up is negative z): 38 degrees high
const vec = v => `vec3(${v.map(x => x.toFixed(5)).join(',')})`;

// ---------- shaders ----------
// What never changes is painted once and kept (the sky, the sunlit lawn, the trees). What changes slowly is worked out per corner, not per dot.
const HEAD = `#version 300 es
precision highp float; precision highp sampler2DShadow;
const vec3 SUN = ${vec(SUN)}, HAZE = vec3(.66,.78,.90), ZENITH = vec3(.105,.255,.545), SUNNY = vec3(1.30,1.17,.96), SHADE = vec3(.40,.46,.55), GRASSY = vec3(.19,.22,.12), LAWN = SHADE * 1.05 + SUNNY * .66;
float glare(float s) { float a = s * s; a *= a * s; float b = a * a; b *= b; b *= b; return .10 * a + .16 * b; }      // s^5 and s^40
vec3 sky(vec3 d) { return mix(ZENITH, HAZE, exp(min(d.z, 0.) * 4.4)) + vec3(1., .84, .58) * glare(max(dot(d, SUN), 0.)); }
vec3 linear(vec3 c) { return mix(c / 12.92, pow((c + .055) / 1.055, vec3(2.4)), step(.04045, c)); }
vec3 shown(vec3 c) {                      // to screen colours: keeps them true and only rolls off the brightest parts
  float x = min(c.r, min(c.g, c.b)), o = x < .08 ? x - 6.25 * x * x : .04; c -= o; float p = max(c.r, max(c.g, c.b)), s = .76, d = .24;
  if (p > s) { float q = 1. - d * d / (p + d - s); c *= q / p; c = mix(vec3(q), c, 1. / (.15 * (p - q) + 1.)); }
  c = max(c, 0.); vec3 a = sqrt(c), b = sqrt(a); return max(.662002687 * a + .68412206 * b - .323583601 * sqrt(b) - .0225411470 * c, 0.); }
`;
const SHADOW = `uniform sampler2DShadow uDark; uniform mat4 uSunView; uniform vec2 uSoft;
float sunlit(vec3 p) { vec3 q = (uSunView * vec4(p, 1.)).xyz * .5 + .5; if (q.x < .004 || q.y < .004 || q.x > .996 || q.y > .996) return 1.; float e = uSoft.x;
  if (uSoft.y < .5) return .5 * (texture(uDark, q + vec3(-.5 * e, .3 * e, 0.)) + texture(uDark, q + vec3(.5 * e, -.3 * e, 0.)));
  return (texture(uDark, q) * 2. + texture(uDark, q + vec3(-.94 * e, -.40 * e, 0.)) + texture(uDark, q + vec3(.95 * e, -.77 * e, 0.)) + texture(uDark, q + vec3(-.09 * e, -.93 * e, 0.)) + texture(uDark, q + vec3(.34 * e, .29 * e, 0.)) + texture(uDark, q + vec3(-.92 * e, .46 * e, 0.)) + texture(uDark, q + vec3(-.38 * e, .08 * e, 0.)) + texture(uDark, q + vec3(.20 * e, .98 * e, 0.)) + texture(uDark, q + vec3(.88 * e, .38 * e, 0.))) * .1; }
`;
const LIGHT = `vec3 gleam;                 // what a surface shows in the shade, and what the sun adds to it
void light(vec3 N, vec3 V, vec3 base, vec3 m, float nook, out vec3 dark, out vec3 sun) {
  float nv = max(dot(N, V), .001), rim = 1. - nv, rough = m.x, metal = m.y, nl = max(dot(N, SUN), 0.); vec3 around = mix(GRASSY, SHADE, smoothstep(.05, .95, .5 - .5 * N.z)) * nook, H = normalize(V + SUN), F0 = mix(vec3(.04), base, metal), R = reflect(-V, N);
  float nh = max(dot(N, H), 0.), vh = 1. - max(dot(V, H), 0.), a = rough * rough, a2 = a * a, d = nh * nh * (a2 - 1.) + 1., k = (rough + 1.) * (rough + 1.) * .125, r3 = rim * rim * rim, v2 = vh * vh;
  gleam = SUNNY * nl * (F0 + (1. - F0) * v2 * v2 * vh) * a2 / (d * d * 4. * (nl * (1. - k) + k) * (nv * (1. - k) + k));
  float low = 1. - max(-R.z, 0.), l2 = low * low; vec3 up = mix(ZENITH, HAZE, l2 * l2) + vec3(1., .84, .58) * glare(max(dot(R, SUN), 0.)); up = mix(up, vec3(dot(up, vec3(.25,.65,.10))), .35 + .5 * rough); vec3 mirror = mix(mix(GRASSY * .7, up, smoothstep(-.12, .10 + rough * .3, -R.z)), around, rough * rough) * mix(1., nook, .8);   // rough parts mirror the whole sky at once, which is nearly grey
  vec4 r = rough * vec4(-1., -.0275, -.572, .022) + vec4(1., .0425, 1.04, -.04); vec2 ab = vec2(-1.04, 1.04) * (min(r.x * r.x, r3 * r3) * r.x + r.y) + r.zw;
  dark = base * (1. - metal) * around + mirror * (F0 * ab.x + ab.y) + base * m.z * 2.4; sun = base * (1. - metal) * SUNNY * nl + min(gleam, vec3(6.)); }
`;
const BODY = `layout(location=0) in vec3 aP; layout(location=1) in vec3 aN; layout(location=2) in vec4 aC; layout(location=3) in vec4 aM; layout(location=4) in vec2 aU; uniform mat4 uB[10]; uniform mat4 uV;`;
const WHOLE = `out vec2 vQ; void main() { vQ = vec2(gl_VertexID == 1 ? 2. : 0., gl_VertexID == 2 ? 2. : 0.); gl_Position = vec4(vQ * 2. - 1., 0., 1.); }`;      // fills the picture, 0 to 1 across
const SHADERS = {
  // Painted once, in build().
  sky: [`uniform vec3 uF, uX, uY; out vec3 vD; void main() { vec2 q = vec2(gl_VertexID == 1 ? 3. : -1., gl_VertexID == 2 ? 3. : -1.); vD = uF + q.x * uX + q.y * uY; gl_Position = vec4(q, 0., 1.); }`,
  `in vec3 vD; uniform sampler2D uPic; out vec4 o;
float ridge(float a, float k, float s) { return textureLod(uPic, vec2(a * k + s, s * .37), 0.).r; }
void main() { vec3 d = normalize(vD), c = sky(d); float h = -d.z;
  if (h > .012) { vec2 q = d.xy / (h + .20) * .085 + vec2(.13, .52); float fine = texture(uPic, q * 3.1 + .4).g * .24 + texture(uPic, q * 8.7).r * .13 + texture(uPic, q * 23.).g * .07, n = texture(uPic, q).r * .56 + fine, m = texture(uPic, q + SUN.xy * .020).r * .56 + texture(uPic, q * 3.1 + .4 + SUN.xy * .020).g * .24 + .10; float t = smoothstep(.505, .635, n) * smoothstep(.012, .11, h); float bright = clamp(.66 + (n - m) * 3.0, 0., 1.); c = mix(c, mix(vec3(.62,.69,.79), vec3(1.12,1.08,1.02), bright), t * .95); }
  float s = dot(d, SUN); c += vec3(1., .92, .76) * smoothstep(.99955, .99985, s) * 4.;
  float a = atan(d.y, d.x) / 6.28319, e = .0012; vec3 hz = sky(normalize(vec3(d.xy, 0.)));
  float h1 = .014 + .052 * smoothstep(.3, .8, ridge(a, 2., .13)) + .010 * ridge(a, 9., .57), h2 = .006 + .030 * smoothstep(.35, .75, ridge(a, 3., .71)) + .008 * ridge(a, 14., .23);
  c = mix(c, mix(vec3(.20,.30,.42), hz, .66), smoothstep(h1 + e, h1 - e, h)); c = mix(c, mix(vec3(.13,.21,.17), hz, .50), smoothstep(h2 + e, h2 - e, h));
  o = vec4(shown(c), 1.); }`],
  lawn: [WHOLE, `in vec2 vQ; uniform sampler2D uPic; out vec4 o; void main() { o = vec4(shown(mix(texture(uPic, vQ * 4.).rgb, texture(uPic, vec2(-vQ.y, vQ.x) + .37).rgb, .34) * LAWN), 1.); }`],      // 4.8 x 4.8 m in full sun
  patches: [WHOLE, `in vec2 vQ; uniform sampler2D uPic; out vec4 o;                    // 149.76 x 149.76 m: lighter and darker areas, and the mown stripes in the alpha
void main() { vec3 m = mix(vec3(.86,.93,.80), vec3(1.16,1.06,1.02), smoothstep(.30, .70, texture(uPic, vQ * 3.).r)) * mix(.88, 1.12, smoothstep(.3, .7, texture(uPic, vQ + .31).r)); o = vec4(pow(m, vec3(.5)) * .5, clamp(sin(dot(vQ, vec2(16., 44.)) * 6.283185) / .25, -1., 1.) * .5 + .5); }`],
  leaves: [WHOLE, `in vec2 vQ; uniform sampler2D uPic; out vec4 o; void main() { vec4 t = texture(uPic, vQ); o = t.a < .004 ? vec4(0.) : vec4(shown(linear(t.rgb / t.a) * vec3(1.05, 1.02, .92)) * t.a, t.a); }`],
  // Drawn for every picture.
  solid: [`${BODY} out vec3 vP, vN; out vec4 vC; out vec3 vM; out vec2 vU;
void main() { mat4 b = uB[int(aM.w * 255. + .5)]; vec4 p = b * vec4(aP, 1.); vP = p.xyz; vN = mat3(b) * aN; vC = vec4(aC.rgb * aC.rgb, aC.a); vM = aM.xyz; vU = aU; gl_Position = uV * p; }`,
  `in vec3 vP, vN; in vec4 vC; in vec3 vM; in vec2 vU; uniform vec3 uEye; uniform sampler2D uPic; uniform vec4 uKind, uHaze; ${SHADOW}${LIGHT} out vec4 o;   // uKind.x: 0 solid, 1 clear, 2 the simulated twin
void main() { vec3 N = normalize(vN), V = normalize(uEye - vP); float rim = 1. - max(dot(N, V), .001);
  if (uKind.x > 1.5) { float g = rim * rim; vec3 c = mix(vec3(.05,.24,.66), vec3(.34,.70,1.10), g) * (.65 + .35 * max(-N.z, 0.)); float a = mix(.42, .94, g); o = vec4(shown(c) * a, a); return; }
  vec3 dark, sun; light(N, V, vC.rgb * texture(uPic, vU).rgb, vM, vC.a, dark, sun); float lit = dot(N, SUN) > 0. ? sunlit(vP + N * .004) : 0.; vec3 c = (dark + sun * lit) * uHaze.a + uHaze.rgb;
  if (uKind.x > .5) { float al = clamp(mix(uKind.y, .85, rim * rim * rim) + max(gleam.r * lit, 0.) * .8, 0., 1.); o = vec4(shown(c) * al, al); return; }
  o = vec4(shown(c), 1.); }`],
  small: [`${BODY} uniform vec3 uEye; uniform vec4 uHaze; ${LIGHT} out vec3 vP, vDark, vLit; out vec2 vU;        // things that are small on the screen: light per corner, shadow per dot
void main() { mat4 b = uB[int(aM.w * 255. + .5)]; vec4 p = b * vec4(aP, 1.); vec3 N = normalize(mat3(b) * aN), d, s; light(N, normalize(uEye - p.xyz), aC.rgb * aC.rgb, aM.xyz, aC.a, d, s); vDark = shown(d * uHaze.a + uHaze.rgb); vLit = shown((d + s) * uHaze.a + uHaze.rgb); vP = p.xyz + N * .004; vU = aU; gl_Position = uV * p; }`,
  `in vec3 vP, vDark, vLit; in vec2 vU; uniform sampler2D uPic; ${SHADOW} out vec4 o; void main() { o = vec4(mix(vDark, vLit, sunlit(vP)) * sqrt(texture(uPic, vU).rgb), 1.); }`],
  dark: [`${BODY} void main() { gl_Position = uV * uB[int(aM.w * 255. + .5)] * vec4(aP, 1.); }`, `void main() {}`],
  dots: [`${BODY} void main() { gl_Position = uV * uB[int(aM.w * 255. + .5)] * vec4(aP, 1.); }`, `void main() { if (mod(floor(gl_FragCoord.x) + 2. * floor(gl_FragCoord.y), 4.) >= 1.) discard; }`],      // a quarter of a shadow: spinning props, the twin
  ground: [`layout(location=0) in vec3 aG; uniform mat4 uV; uniform vec3 uEye; uniform float uFocal; uniform sampler2D uLawn; out vec2 vP; out vec4 vTone; out vec3 vLines;      // rings around the camera; haze and glow change so slowly that the corners are enough
void main() { float h = -uEye.z, far = length(vec2(aG.z, h)); vec2 d = aG.xy * aG.z; vec3 v = vec3(d, h) / far, G = vec3(.0578, .0982, .0198), H = sky(vec3(aG.xy, 0.)) * .97, L = LAWN + SUNNY * .55 * pow(max(dot(v, SUN), 0.), 3.);
  vec3 a = shown(G * LAWN), b = shown(G * L), c = shown(mix(G * L, H, 1. - exp(-far * .0006))), e = textureLod(uLawn, vec2(.5), 12.).rgb, w = shown(H); float keep = clamp((w.g - c.g) / (w.g - b.g), 0., 1.) * b.g / a.g; vTone = vec4(e + c - a - keep * e, keep);
  vLines = vec3((.045 + .075 * dot(v.xy, vec2(.940, -.342))) * exp(-1.1 * far * far / (uFocal * h)) * .72, .07 * exp(-far * .11), .10 * exp(-far * .034)); vP = uEye.xy + d; gl_Position = uV * vec4(vP, 0., 1.); }`,
  `in vec2 vP; in vec4 vTone; in vec3 vLines; uniform sampler2D uLawn, uPatch; uniform float uSharp; out vec4 o;
void main() { vec4 m = texture(uPatch, vP * .00667735); vec3 c = texture(uLawn, vP * .2083333, uSharp).rgb * (m.rgb * 2. + (m.a * 2. - 1.) * vLines.x) * vTone.a + vTone.rgb;
  vec2 e = fwidth(vP) + 1e-5, a = abs(fract(vP - .5) - .5) / e, b = abs(fract(vP * .2 - .5) - .5) * 5. / e; o = vec4(c + (1. - min(min(a.x, a.y) * .8, 1.)) * vLines.y + (1. - min(min(b.x, b.y) * .7, 1.)) * vLines.z, 1.); }`],
  shade: [`uniform mat4 uV; uniform vec2 uAt[4]; out vec3 vP; void main() { vP = vec3(uAt[gl_VertexID], 0.); gl_Position = uV * vec4(vP, 1.); }`,        // darkens the lawn where shadows can fall
  `in vec3 vP; uniform vec4 uBlob[3]; ${SHADOW} out vec4 o;
void main() { float open = 1.; for (int i = 0; i < 3; i++) { vec2 q = (vP.xy - uBlob[i].xy) / uBlob[i].z; float b = max(1. - dot(q, q) * .25, 0.); b *= b; open *= 1. - uBlob[i].w * b * b; } o = vec4(sqrt((SHADE * 1.05 * open + SUNNY * .66 * sunlit(vP)) / LAWN), 1.); }`],
  copy: [WHOLE, `uniform sampler2D uPic; out vec4 o; void main() { o = texelFetch(uPic, ivec2(gl_FragCoord.xy), 0); }`],
  box: [`layout(location=0) in vec3 aD; layout(location=1) in vec2 aU; uniform mat4 uV; out vec2 vU; void main() { vU = aU; gl_Position = (uV * vec4(aD, 0.)).xyww; }`, `in vec2 vU; uniform sampler2D uSky; out vec4 o; void main() { o = texture(uSky, vU); }`],
  tree: [`layout(location=0) in vec4 aT; layout(location=1) in vec2 aK; uniform mat4 uV; uniform vec3 uEye, uTint; out vec2 vU; out vec4 vTone;
void main() { vec2 q = vec2(gl_VertexID & 1, gl_VertexID >> 1), to = aT.xy - uEye.xy; float d = length(to); vec2 r = vec2(-to.y, to.x) / d; vec3 p = vec3(aT.xy + r * (q.x - .5) * aT.z * .8, (.03 - q.y) * aT.z), G = vec3(.045, .085, .03), T = G * mix(.80, 1.12, aT.w), a = shown(G), b = shown(T), c = shown(mix(T, uTint, 1. - exp(-d * .0017))), w = shown(uTint);
  float keep = clamp((w.g - c.g) / (w.g - b.g), 0., 1.) * b.g / a.g; vTone = vec4(c - keep * a, keep); vU = vec2((aK.x + mix(q.x, 1. - q.x, step(.5, fract(aT.w * 7.)))) * .25, 1. - q.y); gl_Position = uV * vec4(p, 1.); }`,
  `in vec2 vU; in vec4 vTone; uniform sampler2D uTree; out vec4 o; void main() { vec4 t = texture(uTree, vU); if (t.a < .02) discard; o = vec4(t.rgb * vTone.a + vTone.rgb * t.a, t.a); }`],
  disc: [`${BODY} out vec3 vP; out vec2 vQ; void main() { vec4 p = uB[0] * vec4(aP, 1.); vP = p.xyz; vQ = aU; gl_Position = uV * p; }`,        // a prop too fast to see
  `in vec3 vP; in vec2 vQ; uniform vec3 uEye; uniform vec4 uSpin; uniform vec3 uUp; ${SHADOW} out vec4 o;
void main() { float r = vQ.y, a = vQ.x - uSpin.x, solid = r < .3 ? mix(.30, .27, r / .3) : mix(.27, .055, (r - .3) / .7), edge = smoothstep(1., .985, r) * smoothstep(.055, .075, r), ghost = pow(abs(cos(a)), 26.) * .55 + pow(abs(cos(a + .9)), 26.) * .20;
  vec3 V = normalize(uEye - vP), R = reflect(-V, uUp * sign(dot(uUp, V))); float al = (solid * 1.15 + ghost * solid * 1.6) * edge * uSpin.y; vec3 c = mix(vec3(.030), sky(normalize(vec3(R.xy, min(R.z, 0.)))) , .16) * (.55 + .45 * sunlit(vP)); al = clamp(al + smoothstep(.955, .985, r) * smoothstep(1., .99, r) * .10 * uSpin.y, 0., .8); if (uSpin.z > .5) c = vec3(.08, .34, .85); o = vec4(shown(c) * al, al); }`],
  strip: [`layout(location=0) in vec3 aP; layout(location=1) in vec4 aC; uniform mat4 uV; out vec4 vC; void main() { vC = aC; gl_Position = uV * vec4(aP, 1.); }`, `in vec4 vC; out vec4 o; void main() { o = vec4(vC.rgb * vC.a, vC.a); }`],
};

// ---------- pictures made on the spot: noise, grass, trees ----------
const random = s => () => { s |= 0; s = s + 0x6D2B79F5 | 0; let t = Math.imul(s ^ s >>> 15, 1 | s); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; };
const sheet = (w, h, fn) => { const c = document.createElement('canvas'); c.width = w; c.height = h; fn(c.getContext('2d'), w, h); return c; };
function noise(N) {                       // soft blotches that repeat without a seam: two of them, in red and green
  const out = new Uint8Array(N * N * 2), R = random(11);
  for (const ch of [0, 1]) {
    const sum = new Float32Array(N * N); let amp = 1, all = 0;
    for (let f = 4; f <= 128; f *= 2) { const G = new Float32Array(f * f).map(() => R()), s = N / f; all += amp; for (let y = 0; y < N; y++) { const v = y / s, y0 = v | 0, y1 = (y0 + 1) % f, b = v - y0, t = b * b * (3 - 2 * b); for (let x = 0; x < N; x++) { const u = x / s, x0 = u | 0, x1 = (x0 + 1) % f, a = u - x0, q = a * a * (3 - 2 * a), l = G[y0 * f + x0] + (G[y0 * f + x1] - G[y0 * f + x0]) * q, m = G[y1 * f + x0] + (G[y1 * f + x1] - G[y1 * f + x0]) * q; sum[y * N + x] += amp * (l + (m - l) * t); } } amp *= 0.5; }
    for (let i = 0; i < N * N; i++) out[2 * i + ch] = clamp(((sum[i] / all - 0.5) * 1.5 + 0.5) * 255, 0, 255);
  }
  return out;
}
const grass = () => sheet(1024, 1024, (g, N) => {        // 1.2 x 1.2 m of lawn, short blades from dark to light
  const R = random(5); g.fillStyle = 'rgb(58,76,34)'; g.fillRect(0, 0, N, N); g.lineCap = 'round';
  for (let i = 0; i < 64; i++) {
    const t = i / 63; g.strokeStyle = `hsl(${72 + R() * 24},${32 + R() * 16}%,${19 + t * 24 + R() * 8}%)`; g.lineWidth = 1.2 + R() * 1.5; g.beginPath();
    for (let k = 0; k < 420; k++) { const x = R() * N, y = R() * N, a = R() * 6.283, l = 9 + R() * 17, b = (R() - 0.5) * 9, c = Math.cos(a), s = Math.sin(a); for (const X of x < 32 ? [x, x + N] : x > N - 32 ? [x, x - N] : [x]) for (const Y of y < 32 ? [y, y + N] : y > N - 32 ? [y, y - N] : [y]) { g.moveTo(X, Y); g.quadraticCurveTo(X + c * l / 2 - s * b, Y + s * l / 2 + c * b, X + c * l, Y + s * l); } }
    g.stroke();
  }
});
const trees = () => sheet(1024, 320, (g, W, H) => {      // four trees side by side, leaves painted from the shaded side to the sunny side
  const R = random(23), L = unit([-0.45, -0.62, 0.64]);
  const crown = (lobes, hue, n, size) => {
    const top = Math.min(...lobes.map(l => l[1] - l[2])), low = Math.max(...lobes.map(l => l[1] + l[2])), area = lobes.reduce((s, l) => s + l[2] * l[2], 0), leaves = [];
    for (let i = 0; i < n; i++) { let k = R() * area, l = lobes[0]; for (const q of lobes) { k -= q[2] * q[2]; if (k <= 0) { l = q; break; } } const a = R() * 6.283, d = Math.sqrt(R()) * (0.94 + 0.12 * R()), x = Math.cos(a) * d, y = Math.sin(a) * d * 0.9, z = Math.sqrt(Math.max(0, 1 - x * x - y * y)), X = l[0] + x * l[2], Y = l[1] + y * l[2]; leaves.push([X, Y, clamp(0.16 + 0.62 * Math.max(0, x * L[0] + y * L[1] + z * L[2]) + 0.24 * (1 - (Y - top) / (low - top)) + (R() - 0.5) * 0.16, 0, 1)]); }
    leaves.sort((a, b) => a[2] - b[2]); for (const [x, y, s] of leaves) { g.fillStyle = `hsl(${hue + 16 * s + R() * 8},${34 + 10 * R()}%,${8 + 34 * s}%)`; g.beginPath(); g.ellipse(x, y, size * (0.7 + R() * 0.7), size * (0.45 + R() * 0.4), R() * 3.2, 0, 7); g.fill(); }
  };
  const trunk = (x, w, y0, y1) => { const s = g.createLinearGradient(x - w, 0, x + w, 0); s.addColorStop(0, '#6d5a45'); s.addColorStop(1, '#2e261e'); g.fillStyle = s; g.beginPath(); g.moveTo(x - w, y0); g.quadraticCurveTo(x - w * 0.5, (y0 + y1) / 2, x - w * 0.45, y1); g.lineTo(x + w * 0.45, y1); g.quadraticCurveTo(x + w * 0.5, (y0 + y1) / 2, x + w, y0); g.fill(); };
  const foot = x => { g.save(); g.translate(x, H - 10); g.scale(1, 0.09); const s = g.createRadialGradient(0, 0, 0, 0, 0, 90); s.addColorStop(0, 'rgba(22,32,14,.75)'); s.addColorStop(1, 'rgba(22,32,14,0)'); g.fillStyle = s; g.fillRect(-90, -90, 180, 180); g.restore(); };
  for (const x of [128, 384, 640, 896]) foot(x); trunk(128, 11, H - 8, 190); trunk(384, 9, H - 8, 200); trunk(640, 7, H - 8, 210); trunk(896, 7, H - 8, 230);
  crown([[128, 120, 74], [74, 150, 50], [184, 146, 52], [104, 74, 46], [158, 78, 44], [128, 178, 50]], 74, 2600, 5);
  crown([[384, 126, 78], [350, 86, 48], [420, 92, 48], [384, 184, 58]], 84, 2300, 5);
  crown([[640, 74, 36], [628, 120, 42], [654, 126, 42], [640, 176, 48], [640, 216, 38]], 66, 1700, 4.4);
  { const cone = []; for (let i = 0; i < 9; i++) { const y = 34 + i * 27; cone.push([896, y, 13 + i * 7.4]); } crown(cone.map(([x, y, r]) => [x + (R() - 0.5) * 6, y, r]), 104, 2300, 4.2); }
});

// ---------- the view ----------
K.View = class {
  constructor(canvas) {
    this.cv = canvas; this.az = 0.5; this.el = 0.2; this.dist = 4.2; this.look = [0, 0, -0.5]; this.W = this.H = 100; this.gait = { step: 0, f: 0, s: 0, last: null }; this.level = -1;
    const probe = document.createElement('canvas').getContext('webgl2'), info = probe && probe.getExtension('WEBGL_debug_renderer_info'), name = info ? String(probe.getParameter(info.UNMASKED_RENDERER_WEBGL)) : '';
    this.soft = /basic render|swiftshader|llvmpipe|software|warp/i.test(name); const off = probe && probe.getExtension('WEBGL_lose_context'); if (off) off.loseContext();
    this.gl = canvas.getContext('webgl2', { alpha: false, antialias: true, stencil: true }); if (!this.gl) return;
    this.shapes = { drone: K.droneShape(), droneLight: K.droneShape(true), tank: K.tankShape(), cw: K.propShape(1), ccw: K.propShape(-1), mat: K.matShape(), person: K.personShape(), personLight: K.personShape(true) }; this.pics = { sheet: K.sheet(), grass: grass(), trees: trees(), noise: noise(512) };
    canvas.addEventListener('webglcontextlost', e => { e.preventDefault(); this.lost = true; }); canvas.addEventListener('webglcontextrestored', () => { this.lost = false; this.build(); this.resize(); }); this.build(); this.resize();
  }
  build() {
    const gl = this.gl, P = this.prog = {}; this.level = -1; this.back = this.eye = null;
    for (const n in SHADERS) { const p = gl.createProgram(); SHADERS[n].forEach((src, i) => { const s = gl.createShader(i ? gl.FRAGMENT_SHADER : gl.VERTEX_SHADER); gl.shaderSource(s, HEAD + src); gl.compileShader(s); gl.attachShader(p, s); p['s' + i] = s; }); gl.linkProgram(p); P[n] = { p, u: {} }; }
    for (const n in P) { const { p, u } = P[n]; if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw Error(n + ': ' + (gl.getShaderInfoLog(p.s0) || gl.getShaderInfoLog(p.s1) || gl.getProgramInfoLog(p))); for (let i = gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS); i--;) { const a = gl.getActiveUniform(p, i).name; u[a.replace('[0]', '')] = gl.getUniformLocation(p, a); } }
    const sharp = gl.getExtension('EXT_texture_filter_anisotropic'), room = gl.createFramebuffer();
    const pic = (unit, fill, o = {}) => { const t = gl.createTexture(); gl.activeTexture(gl.TEXTURE0 + unit); gl.bindTexture(gl.TEXTURE_2D, t); fill(); gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, o.flat ? gl.LINEAR : gl.LINEAR_MIPMAP_LINEAR); if (o.edge) for (const k of [gl.TEXTURE_WRAP_S, gl.TEXTURE_WRAP_T]) gl.texParameteri(gl.TEXTURE_2D, k, gl.CLAMP_TO_EDGE); if (!o.flat) gl.generateMipmap(gl.TEXTURE_2D); if (sharp && o.sharp > 1) gl.texParameterf(gl.TEXTURE_2D, sharp.TEXTURE_MAX_ANISOTROPY_EXT, Math.min(o.sharp, gl.getParameter(sharp.MAX_TEXTURE_MAX_ANISOTROPY_EXT))); return t; };
    const from = (c, kind) => () => gl.texImage2D(gl.TEXTURE_2D, 0, kind, gl.RGBA, gl.UNSIGNED_BYTE, c), paint = (n, w, h, set) => () => {      // draws a picture with shader n; the source is on unit 7
      const t = gl.getParameter(gl.TEXTURE_BINDING_2D), { p, u } = P[n]; gl.texStorage2D(gl.TEXTURE_2D, 1 + Math.floor(Math.log2(Math.max(w, h))), gl.RGBA8, w, h); gl.bindFramebuffer(gl.FRAMEBUFFER, room); gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, t, 0);
      for (const k of [gl.DEPTH_TEST, gl.BLEND, gl.CULL_FACE, gl.STENCIL_TEST]) gl.disable(k); gl.viewport(0, 0, w, h); gl.useProgram(p); gl.uniform1i(u.uPic, 7); if (set) set(u); gl.bindVertexArray(this.empty); gl.drawArrays(gl.TRIANGLES, 0, 3); gl.bindFramebuffer(gl.FRAMEBUFFER, null); };
    this.empty = gl.createVertexArray(); const old = [];
    pic(0, from(this.pics.sheet, gl.SRGB8_ALPHA8), { edge: 1, sharp: this.soft ? 1 : 4 });
    old.push(pic(7, from(this.pics.grass, gl.SRGB8_ALPHA8))); pic(1, paint('lawn', 2048, 2048), { sharp: this.soft ? 2 : 8 });
    gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, true); old.push(pic(7, from(this.pics.trees, gl.RGBA8), { edge: 1, flat: 1 })); gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, false); pic(2, paint('leaves', 1024, 320), { edge: 1 });
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1); old.push(pic(7, () => gl.texImage2D(gl.TEXTURE_2D, 0, gl.RG8, 512, 512, 0, gl.RG, gl.UNSIGNED_BYTE, this.pics.noise))); pic(3, paint('patches', 1024, 1024));
    const N = 1536, H = 860, box = [], corners = []; for (const [f, x] of [[[1, 0], [0, 1]], [[0, 1], [-1, 0]], [[-1, 0], [0, -1]], [[0, -1], [1, 0]]]) box.push([[f[0], f[1], -0.44], [x[0], x[1], 0], [0, 0, -0.56], N, H]); box.push([[0, 0, -1], [1, 0, 0], [0, 1, 0], N, N]);     // four walls, from just under the horizon, and a lid
    this.heaven = box.map(([f, x, y, w, h]) => { for (const [i, j] of [[-1, -1], [1, -1], [-1, 1], [-1, 1], [1, -1], [1, 1]]) corners.push(...f.map((v, k) => v + i * x[k] + j * y[k]), 0.5 + i * (0.5 - 0.5 / w), 0.5 + j * (0.5 - 0.5 / h)); return pic(5, paint('sky', w, h, u => { gl.uniform3fv(u.uF, f); gl.uniform3fv(u.uX, x.map(v => v * w / (w - 1))); gl.uniform3fv(u.uY, y.map(v => v * h / (h - 1))); }), { edge: 1, flat: 1 }); });
    for (const t of old) gl.deleteTexture(t); gl.deleteFramebuffer(room); const flatVao = (data, parts) => { const v = gl.createVertexArray(); gl.bindVertexArray(v); gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(data), gl.STATIC_DRAW); let at = 0; const all = parts.reduce((a, b) => a + b); parts.forEach((n, i) => { gl.enableVertexAttribArray(i); gl.vertexAttribPointer(i, n, gl.FLOAT, false, all * 4, at * 4); at += n; }); return v; };
    this.boxVao = flatVao(corners, [3, 2]); const ring = [0, .5, 1, 1.7, 2.6, 4, 6, 9, 13, 19, 28, 42, 62, 90, 130, 190, 280, 450, 800, 1700, 5000], R40 = Array.from({ length: 41 }, (_, i) => [Math.cos(i * Math.PI / 20), Math.sin(i * Math.PI / 20)]), G = []; for (let r = 1; r < ring.length; r++) for (let i = 0; i < 40; i++) for (const [a, b] of [[i, r - 1], [i, r], [i + 1, r], [i, r - 1], [i + 1, r], [i + 1, r - 1]]) G.push(...R40[a], ring[b]); this.ringVao = flatVao(G, [3]); this.ringCount = G.length / 3;
    const D = this.darkSize = this.soft ? 1024 : 2048, t = gl.createTexture(); gl.activeTexture(gl.TEXTURE4); gl.bindTexture(gl.TEXTURE_2D, t); gl.texStorage2D(gl.TEXTURE_2D, 1, gl.DEPTH_COMPONENT24, D, D); for (const [k, v] of [[gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR], [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE], [gl.TEXTURE_COMPARE_MODE, gl.COMPARE_REF_TO_TEXTURE], [gl.TEXTURE_COMPARE_FUNC, gl.LEQUAL]]) gl.texParameteri(gl.TEXTURE_2D, k, v);
    this.darkRoom = gl.createFramebuffer(); gl.bindFramebuffer(gl.FRAMEBUFFER, this.darkRoom); gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, t, 0); gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    for (const [n, k, unit] of [['solid', 'uDark', 4], ['shade', 'uDark', 4], ['disc', 'uDark', 4], ['solid', 'uPic', 0], ['small', 'uDark', 4], ['small', 'uPic', 0], ['ground', 'uLawn', 1], ['ground', 'uPatch', 3], ['tree', 'uTree', 2], ['box', 'uSky', 5], ['copy', 'uPic', 6]]) { gl.useProgram(P[n].p); gl.uniform1i(P[n].u[k], unit); }
    const M = this.mesh = {}; for (const n in this.shapes) M[n] = this.load(this.shapes[n]);
    { const m = new K.Mesh(), n = 72, id = [0, 1].map(j => Array.from({ length: n + 1 }, (_, i) => { const a = 2 * Math.PI * i / n, r = j ? 0.127 : 0.007, k = m.put([r * Math.cos(a), r * Math.sin(a), -0.0452], [0, 0, -1]); m.U.splice(-2, 2, a, j ? 1 : 0.055); return k; })); for (let i = 0; i < n; i++) m.quad(id[0][i], id[0][i + 1], id[1][i + 1], id[1][i]); M.disc = this.load(m); }
    // Trees: a far row all the way round and some groups in front of it, all well outside where the real flights went.
    const R = random(3), T = []; for (let i = 0; i < 190; i++) { const a = 2 * Math.PI * (i + R()) / 190, r = 235 + 60 * R(); if (Math.sin(a * 3 + 1) + Math.sin(a * 7) * 0.6 > -0.9) T.push([r * Math.cos(a), r * Math.sin(a), 9 + 8 * R(), R(), Math.floor(R() * 3.6)]); }
    for (let c = 0; c < 13; c++) { const a = 2 * Math.PI * (c + 0.8 * R()) / 13, r = 118 + 70 * R(), k = Math.floor(R() * 4); for (let i = 0; i < 3 + 6 * R(); i++) T.push([r * Math.cos(a) + (R() - 0.5) * 44, r * Math.sin(a) + (R() - 0.5) * 44, 8 + 7 * R(), R(), R() < 0.7 ? k : Math.floor(R() * 4)]); }
    T.sort((a, b) => Math.hypot(b[0], b[1]) - Math.hypot(a[0], a[1])); this.treeCount = T.length; this.treeVao = gl.createVertexArray(); gl.bindVertexArray(this.treeVao); gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(T.flatMap(t => [t[0], t[1], t[2], t[3], t[4], 0])), gl.STATIC_DRAW); gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 24, 0); gl.vertexAttribDivisor(0, 1); gl.enableVertexAttribArray(1); gl.vertexAttribPointer(1, 2, gl.FLOAT, false, 24, 16); gl.vertexAttribDivisor(1, 1);
    this.stripVao = gl.createVertexArray(); this.stripBuf = gl.createBuffer(); gl.bindVertexArray(this.stripVao); gl.bindBuffer(gl.ARRAY_BUFFER, this.stripBuf); gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 16, 0); gl.enableVertexAttribArray(1); gl.vertexAttribPointer(1, 4, gl.UNSIGNED_BYTE, true, 16, 12);
    gl.bindVertexArray(null);
  }
  load(m) {                               // a shape's corners into the graphics memory
    const gl = this.gl, plain = c => c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4, n = m.P.length / 3, b = new ArrayBuffer(n * 32), f = new Float32Array(b), c = new Uint8Array(b), s = new Int8Array(b), vao = gl.createVertexArray();
    for (let i = 0; i < n; i++) { for (let k = 0; k < 3; k++) { f[8 * i + k] = m.P[3 * i + k]; s[32 * i + 12 + k] = Math.round(clamp(m.N[3 * i + k], -1, 1) * 127); c[32 * i + 20 + k] = Math.round(m.M[4 * i + k] * 255); } for (let k = 0; k < 4; k++) c[32 * i + 16 + k] = k > 2 ? m.C[4 * i + k] : Math.round(255 * Math.sqrt(plain(m.C[4 * i + k] / 255))); c[32 * i + 23] = m.M[4 * i + 3]; f[8 * i + 6] = m.U[2 * i]; f[8 * i + 7] = m.U[2 * i + 1]; }
    gl.bindVertexArray(vao); gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ARRAY_BUFFER, b, gl.STATIC_DRAW); [[3, gl.FLOAT, 0], [3, gl.BYTE, 12], [4, gl.UNSIGNED_BYTE, 16], [4, gl.UNSIGNED_BYTE, 20], [2, gl.FLOAT, 24]].forEach(([k, t, at], i) => { gl.enableVertexAttribArray(i); gl.vertexAttribPointer(i, k, t, t !== gl.FLOAT, 32, at); });
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, n > 65535 ? new Uint32Array(m.I) : new Uint16Array(m.I), gl.STATIC_DRAW); gl.bindVertexArray(null); return { vao, n: m.I.length, t: n > 65535 ? gl.UNSIGNED_INT : gl.UNSIGNED_SHORT };
  }

  // ---------- where the camera is ----------
  resize() {
    const r = this.cv.getBoundingClientRect(), k = Math.min(globalThis.devicePixelRatio || 1, this.soft ? 1.25 : 2); this.W = Math.max(50, r.width); this.H = Math.max(50, r.height); this.k = k; this.room(0, 0, this.W, this.H);
    const w = Math.round(this.W * k), h = Math.round(this.H * k); if (this.cv.width !== w || this.cv.height !== h) { this.cv.width = w; this.cv.height = h; }   // setting a size blanks the picture
  }
  room(x0, y0, x1, y1) { this.cx = (x0 + x1) / 2; this.cy = (y0 + y1) / 2; this.fw = Math.max(120, x1 - x0); this.fh = Math.max(120, y1 - y0); }   // the part no panel covers
  orbit() {                               // camera circling the point it looks at
    const ce = Math.cos(this.el), se = Math.sin(this.el), f = [ce * Math.cos(this.az), ce * Math.sin(this.az), se]; let c = [0, 1, 2].map(i => this.look[i] - f[i] * this.dist);
    if (c[2] > -0.06) { c[2] = -0.06; f[2] = Math.min(se, (this.look[2] + 0.06) / this.dist); const l = Math.hypot(...f); f.forEach((x, i) => { f[i] = x / l; }); }     // on the ground: look up instead of digging in
    this.aim(c, f, [-Math.sin(this.az), Math.cos(this.az), 0], 1.12 * Math.min(this.fw * 1.25, this.fh * 1.05));
  }
  onboard(p, q, tilt) { const f = qrot(q, [Math.cos(tilt), 0, Math.sin(tilt)]), at = qrot(q, K.drone.camera.at); this.aim([0, 1, 2].map(i => p[i] + at[i]), f, qrot(q, [0, 1, 0]), this.frame().w / 2); }   // what the drone's own camera sees
  frame() { const w = Math.min(this.fw * 0.96, this.fh * 0.92 * 4 / 3); return { w, h: w * 0.75, x: this.cx - w / 2, y: this.cy - w * 0.375 }; }   // the camera's 4:3 picture
  aim(c, f, r, F) { this.c = c; this.f = f; this.r = r; this.d = cross(f, r); this.F = F; }
  screen(p) { const a = [p[0] - this.c[0], p[1] - this.c[1], p[2] - this.c[2]], z = dot(a, this.f); return [this.cx + this.F * dot(a, this.r) / z, this.cy + this.F * dot(a, this.d) / z, z]; }
  lens() {                                // the camera as a matrix
    const { c, f, r, d, F, W, H, cx, cy } = this, n = 0.04, far = 9000, A = (far + n) / (far - n), B = -2 * far * n / (far - n), X = r.map((x, i) => 2 * F / W * x + (2 * cx / W - 1) * f[i]), Y = d.map((x, i) => -2 * F / H * x + (1 - 2 * cy / H) * f[i]), Z = f.map(x => A * x);
    return new Float32Array([X[0], Y[0], Z[0], f[0], X[1], Y[1], Z[1], f[1], X[2], Y[2], Z[2], f[2], -dot(c, X), -dot(c, Y), B - dot(c, Z), -dot(c, f)]);
  }

  // ---------- one picture ----------
  // s: { drones: [{ p, q, n, spin, shift, water, ghost, unseen }], person: { p, facing, eyes }, mats: [[x, y]], drops, muzzle, trail }
  shot(s) {
    const NOWHERE = new Float32Array(16).fill(9), gl = this.gl, P = this.prog, M = this.mesh; if (!gl || this.lost) return; const V = this.lens(), things = [], clear = [], discs = [], drones = s.drones || [];
    const place = (p, q) => { const x = qrot(q, [1, 0, 0]), y = qrot(q, [0, 1, 0]), z = qrot(q, [0, 0, 1]); return [x[0], x[1], x[2], 0, y[0], y[1], y[2], 0, z[0], z[1], z[2], 0, p[0], p[1], p[2], 1]; }, shift = (m, x, y, z) => { const o = m.slice(); for (let i = 0; i < 3; i++) o[12 + i] += m[i] * x + m[4 + i] * y + m[8 + i] * z; return o; };
    const roll = (m, a) => { const c = Math.cos(a), t = Math.sin(a), o = m.slice(); for (let i = 0; i < 3; i++) { o[i] = m[i] * c + m[4 + i] * t; o[4 + i] = m[4 + i] * c - m[i] * t; } return o; };   // about its own upright axis
    const fine = p => Math.hypot(p[0] - this.c[0], p[1] - this.c[1]) < 0.0036 * this.F * this.k;      // near enough to see every edge
    const mats = (s.mats || []).map(([x, y]) => ({ m: M.mat, b: new Float32Array(place([x, y, 0], [1, 0, 0, 0])) }));
    for (const d of drones) {
      const at = place(d.p, d.q), { ghost, unseen } = d; things.push({ m: fine(d.p) ? M.drone : M.droneLight, cast: M.droneLight, small: !fine(d.p), b: new Float32Array([...at, ...shift(at, d.shift ? d.shift[0] : 0, d.shift ? d.shift[1] : 0, 0)]), ghost, unseen });
      if (!ghost && !unseen) clear.push({ at: new Float32Array(at), water: d.water || 0 });
      d.n.forEach((n, i) => { const [x, y] = K.MOTORS[i], hub = shift(at, x, y, 0), fast = clamp((n - 45) / 90, 0, 1); if (fast < 1) things.push({ m: i > 1 ? M.cw : M.ccw, b: new Float32Array(roll(hub, d.spin[i])), ghost, unseen }); if (fast > 0) discs.push({ b: new Float32Array(hub), up: [-at[8], -at[9], -at[10]], a: d.spin[i], fast, ghost, unseen }); });
    }
    if (s.person) things.push({ m: fine(s.person.p) ? M.person : M.personLight, cast: M.personLight, small: !fine(s.person.p), b: this.pose(s.person) });

    // 1. What the sun sees: decides what is in shadow. Follows the first drone, and takes in the rest when they are near it.
    const pts = drones.map(d => d.p); if (s.person) pts.push([s.person.p[0], s.person.p[1], -0.9]); if (!pts.length) pts.push(this.look); const U = unit(cross(SUN, [0, 0, 1])), W = cross(SUN, U), flat = p => [dot(p, U), dot(p, W)], lo = flat(pts[0]), hi = [...lo]; for (const p of pts.slice(1).map(flat)) if (Math.hypot(p[0] - (lo[0] + hi[0]) / 2, p[1] - (lo[1] + hi[1]) / 2) < 7) for (const i of [0, 1]) { lo[i] = Math.min(lo[i], p[i]); hi[i] = Math.max(hi[i], p[i]); }
    const half = Math.max(hi[0] - lo[0], hi[1] - lo[1]) / 2 + 1.05, D = this.darkSize, cell = 2 * half / D, mid = [0, 1].map(i => Math.round((lo[i] + hi[i]) / 2 / cell) * cell), deep = 90, C = dot(pts[0], SUN);
    const S = new Float32Array([U[0] / half, W[0] / half, -SUN[0] / deep, 0, U[1] / half, W[1] / half, -SUN[1] / deep, 0, U[2] / half, W[2] / half, -SUN[2] / deep, 0, -mid[0] / half, -mid[1] / half, C / deep, 1]);
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.darkRoom); gl.viewport(0, 0, D, D); gl.enable(gl.DEPTH_TEST); gl.depthMask(true); gl.depthFunc(gl.LEQUAL); gl.disable(gl.BLEND); gl.disable(gl.CULL_FACE); gl.colorMask(false, false, false, false); gl.clear(gl.DEPTH_BUFFER_BIT); gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1.6, 3);
    const haze = (x, y) => { const h = Math.max(0, (x * SUN[0] + y * SUN[1]) / (Math.hypot(x, y) || 1)) ** 5; return [0.66 + 0.10 * h, 0.78 + 0.084 * h, 0.90 + 0.058 * h]; };     // the colour things fade to in that direction
    let u; const put = (t, m = t.m) => { gl.bindVertexArray(m.vao); gl.uniformMatrix4fv(u.uB, false, t.b); if (u.uHaze) { const d = [0, 1, 2].map(i => t.b[12 + i] - this.c[i]), k = 1 - Math.exp(-Math.hypot(...d) * 0.0011); gl.uniform4f(u.uHaze, ...haze(d[0], d[1]).map(c => c * k), 1 - k); } gl.drawElements(gl.TRIANGLES, m.n, m.t, 0); };
    const cast = n => { u = P[n].u; gl.useProgram(P[n].p); gl.uniformMatrix4fv(u.uV, false, S); };
    cast('dark'); for (const t of things) if (!t.ghost) put(t, t.cast); cast('dots'); for (const t of things) if (t.ghost) put(t, t.cast); for (const d of discs) if (!d.ghost) put({ m: M.disc, b: d.b }); gl.disable(gl.POLYGON_OFFSET_FILL); gl.colorMask(true, true, true, true); gl.bindFramebuffer(gl.FRAMEBUFFER, null);

    // 2. The scene itself, nearest things first, so nothing is painted twice. While the camera rests, the lawn, sky and trees are painted once and reused.
    const high = Math.max(0, ...drones.map(d => -d.p[2] - 0.2)), soft = Math.max(1.2 / D, clamp(high * 0.012, 0.004, 0.05) / (2 * half)), use = (n, dry) => { const q = P[n]; u = q.u; gl.useProgram(q.p); if (u.uV) gl.uniformMatrix4fv(u.uV, false, V); if (u.uEye) gl.uniform3fv(u.uEye, this.c); if (u.uSunView) { gl.uniformMatrix4fv(u.uSunView, false, dry ? NOWHERE : S); gl.uniform2f(u.uSoft, n === 'shade' ? soft : Math.max(1.1 / D, 0.0022 / (2 * half)), this.soft ? 0 : 1); } };
    const F = this.F, lawn = seen => { use('ground'); gl.disable(gl.CULL_FACE); gl.colorMask(seen, seen, seen, false); gl.uniform1f(u.uFocal, F * this.k); gl.uniform1f(u.uSharp, this.soft ? -0.7 : 0); gl.bindVertexArray(this.ringVao); gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1.5, 4); gl.drawArrays(gl.TRIANGLES, 0, this.ringCount); gl.disable(gl.POLYGON_OFFSET_FILL); gl.colorMask(true, true, true, true); };      // pushed back a hair: the mat is only 4 mm thick
    const backdrop = all => { use('small', true); gl.enable(gl.CULL_FACE); gl.cullFace(gl.BACK); for (const t of mats) put(t); lawn(true); use('box'); gl.bindVertexArray(this.boxVao); gl.activeTexture(gl.TEXTURE5); this.heaven.forEach((t, i) => { gl.bindTexture(gl.TEXTURE_2D, t); gl.drawArrays(gl.TRIANGLES, 6 * i, 6); }); if (all) { gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA); gl.depthMask(false); wood(); gl.disable(gl.BLEND); gl.depthMask(true); } };
    const wood = () => { use('tree'); gl.disable(gl.CULL_FACE); gl.uniform3f(u.uTint, ...haze(this.f[0], this.f[1])); gl.bindVertexArray(this.treeVao); gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, this.treeCount); };
    const eye = [this.c, this.f, this.r, F, this.cx, this.cy, this.cv.width, this.cv.height, s.mats].join(), still = eye === this.eye; this.eye = eye; if (still) this.keep(eye, backdrop);
    gl.viewport(0, 0, this.cv.width, this.cv.height); gl.clear(gl.DEPTH_BUFFER_BIT | gl.STENCIL_BUFFER_BIT); if (still) { gl.disable(gl.DEPTH_TEST); gl.disable(gl.CULL_FACE); use('copy'); gl.bindVertexArray(this.empty); gl.drawArrays(gl.TRIANGLES, 0, 3); gl.enable(gl.DEPTH_TEST); gl.colorMask(false, false, false, false); use('small', true); for (const t of mats) put(t); gl.colorMask(true, true, true, true); if (drones.some(d => -d.p[2] < K.drone.legs - 0.01)) lawn(false); }       // lying on its side, parts of the drone dip under the grass
    gl.enable(gl.CULL_FACE); gl.cullFace(gl.BACK); gl.enable(gl.STENCIL_TEST); gl.stencilFunc(gl.ALWAYS, 1, 255); gl.stencilOp(gl.KEEP, gl.KEEP, gl.REPLACE); for (const near of [true, false]) { const some = things.filter(t => !t.ghost && !t.unseen && !t.small === near); if (some.length) { use(near ? 'solid' : 'small'); if (near) gl.uniform4f(u.uKind, 0, 0, 0, 0); some.forEach(t => put(t)); } } gl.disable(gl.STENCIL_TEST);
    if (!still) backdrop(false);
    gl.enable(gl.BLEND); gl.depthMask(false); use('shade'); gl.blendFunc(gl.DST_COLOR, gl.ZERO); gl.enable(gl.STENCIL_TEST); gl.stencilFunc(gl.EQUAL, 0, 3); gl.stencilMask(2); gl.stencilOp(gl.KEEP, gl.KEEP, gl.INVERT); gl.disable(gl.DEPTH_TEST); gl.bindVertexArray(this.empty);      // bit 1: real things, bit 2: already shaded
    const B = new Float32Array(12), who = s.person && s.person.p, patch = at => { gl.uniform2fv(u.uAt, at.flat()); gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4); }, around = (x, y, r) => patch([[x - r, y - r], [x + r, y - r], [x - r, y + r], [x + r, y + r]]);
    const fall = (a, b) => { const q = [0, 1, 2].map(i => U[i] * a + W[i] * b), t = q[2] / SUN[2]; return [q[0] - SUN[0] * t, q[1] - SUN[1] * t]; }, shadow = (ps, r) => { const f = ps.map(flat), a = f.map(p => p[0]), b = f.map(p => p[1]), x0 = Math.min(...a) - r, x1 = Math.max(...a) + r, y0 = Math.min(...b) - r, y1 = Math.max(...b) + r; patch([fall(x0, y0), fall(x1, y0), fall(x0, y1), fall(x1, y1)]); };      // from the sun's view down onto the lawn
    const spots = drones.slice(0, 2).map(d => { const h = Math.max(0, -d.p[2] - K.drone.legs); return [d.p[0], d.p[1], 0.24 + h * 0.35, (d.ghost ? 0.25 : 0.5) * Math.exp(-h * 1.6) * clamp((1.1 - h) / 0.5, 0, 1)]; }); if (who) spots.push([who[0], who[1], 0.30, 0.55]); for (let i = 0; i < 3; i++) B.set(spots[i] || [0, 0, 1, 0], 4 * i); gl.uniform4fv(u.uBlob, B);
    for (const d of drones) shadow([d.p], 0.44 + soft * 2 * half); if (who) shadow([[who[0], who[1], 0], [who[0], who[1], -1.62]], 0.42); for (const [x, y, r, a] of spots) if (a > 0.004) around(x, y, 2 * r); gl.stencilMask(255);
    gl.disable(gl.STENCIL_TEST); gl.enable(gl.DEPTH_TEST); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    if (!still) wood();

    // 3. See-through things.
    if (s.trail && s.trail.length > 1) this.strips([this.ribbon(s.trail, (i, z) => 1.25 * z / F, i => [232, 92, 48, 200 * (i / s.trail.length) ** 0.7])], V);
    const twin = things.filter(t => t.ghost && !t.unseen), solid = on => { gl[on ? 'enable' : 'disable'](gl.STENCIL_TEST); gl.stencilFunc(gl.EQUAL, 0, 1); gl.stencilOp(gl.KEEP, gl.KEEP, gl.KEEP); };    // the twin never covers the real drone
    if (twin.length) { solid(true); gl.enable(gl.CULL_FACE); use('solid'); gl.uniform4f(u.uKind, 2, 0, 0, 0); gl.colorMask(false, false, false, false); gl.depthMask(true); twin.forEach(t => put(t)); gl.colorMask(true, true, true, true); gl.depthMask(false); twin.forEach(t => put(t)); solid(false); }
    if (clear.length) { use('solid'); gl.enable(gl.CULL_FACE); for (const c of clear) { if (Math.abs(c.water - this.level) > 0.004) { this.level = c.water; if (M.water) gl.deleteVertexArray(M.water.vao); const w = K.waterShape(c.water); M.water = w.I.length ? this.load(w) : null; } if (M.water) { gl.uniform4f(u.uKind, 1, 0.72, 0, 0); put({ m: M.water, b: c.at }); } gl.uniform4f(u.uKind, 1, 0.10, 0, 0); gl.cullFace(gl.FRONT); put({ m: M.tank, b: c.at }); gl.cullFace(gl.BACK); put({ m: M.tank, b: c.at }); } }
    const far = b => Math.hypot(b[12] - this.c[0], b[13] - this.c[1], b[14] - this.c[2]), seen = discs.filter(d => !d.unseen); if (seen.length) { gl.disable(gl.CULL_FACE); use('disc'); for (const d of seen.sort((a, b) => far(b.b) - far(a.b))) { gl.uniform3fv(u.uUp, d.up); gl.uniform4f(u.uSpin, d.a, d.fast * (d.ghost ? 0.8 : 1), d.ghost ? 1 : 0, 0); if (d.ghost) solid(true); put({ m: M.disc, b: d.b }); if (d.ghost) solid(false); } }
    if (s.drops && s.drops.length) this.strips(this.jet(s.drops, s.muzzle), V);
    gl.depthMask(true); gl.disable(gl.BLEND); gl.bindVertexArray(null);
  }

  keep(eye, paint) {                      // the background as seen from here, kept as a picture (copied off the canvas, so its edges are as smooth)
    const gl = this.gl, w = this.cv.width, h = this.cv.height; let b = this.back; if (b && (b.w !== w || b.h !== h)) { gl.deleteTexture(b.t); b = null; } gl.activeTexture(gl.TEXTURE6);
    if (!b) { b = this.back = { w, h, t: gl.createTexture(), eye: '' }; gl.bindTexture(gl.TEXTURE_2D, b.t); gl.texStorage2D(gl.TEXTURE_2D, 1, gl.RGB8, w, h); gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST); }
    if (b.eye !== eye) { b.eye = eye; gl.viewport(0, 0, w, h); gl.clear(gl.DEPTH_BUFFER_BIT); paint(true); gl.activeTexture(gl.TEXTURE6); gl.copyTexSubImage2D(gl.TEXTURE_2D, 0, 0, 0, 0, 0, w, h); }
  }

  // ---------- ribbons that always face the camera: the path flown, the water ----------
  ribbon(pts, wide, colour) {
    const L = [], R = []; for (let i = 0; i < pts.length; i++) { const p = pts[i], a = pts[Math.max(0, i - 1)], b = pts[Math.min(pts.length - 1, i + 1)], e = [this.c[0] - p[0], this.c[1] - p[1], this.c[2] - p[2]], z = Math.max(0.05, -dot(e, this.f)), x = unit(cross([b[0] - a[0], b[1] - a[1], b[2] - a[2]], e)), w = wide(i, z); L.push([p[0] - x[0] * w, p[1] - x[1] * w, p[2] - x[2] * w]); R.push([p[0] + x[0] * w, p[1] + x[1] * w, p[2] + x[2] * w]); }
    const out = []; for (let i = 1; i < pts.length; i++) { const c = colour(i - 1), d = colour(i); out.push([L[i - 1], c], [R[i - 1], c], [L[i], d], [L[i], d], [R[i - 1], c], [R[i], d]); } return out;
  }
  speck(p, r, c) { const a = this.r, b = this.d, o = [p, [...c.slice(0, 3), c[3]]], out = []; let l = null; for (let i = 0; i <= 7; i++) { const x = r * Math.cos(i * 0.8976), y = r * Math.sin(i * 0.8976), q = [[0, 1, 2].map(k => p[k] + a[k] * x + b[k] * y), c]; if (l) out.push(o, l, q); l = q; } return out; }
  strips(list, V) {
    const gl = this.gl, all = list.flat(); if (!all.length) return; const b = new ArrayBuffer(all.length * 16), f = new Float32Array(b), c = new Uint8Array(b); all.forEach(([p, k], i) => { f[4 * i] = p[0]; f[4 * i + 1] = p[1]; f[4 * i + 2] = p[2]; for (let j = 0; j < 4; j++) c[16 * i + 12 + j] = k[j]; });
    gl.useProgram(this.prog.strip.p); gl.uniformMatrix4fv(this.prog.strip.u.uV, false, V); gl.disable(gl.CULL_FACE); gl.bindVertexArray(this.stripVao); gl.bindBuffer(gl.ARRAY_BUFFER, this.stripBuf); gl.bufferData(gl.ARRAY_BUFFER, b, gl.STREAM_DRAW); gl.drawArrays(gl.TRIANGLES, 0, all.length);
  }
  jet(drops, muzzle) {                    // drops that left one after another make one stream, which frays as it flies
    const near = p => clamp((this.screen(p)[2] - 0.04) / 0.5, 0, 1), even = a => a.map((p, i) => i && i < a.length - 1 ? p.map((x, k) => (a[i - 1][k] + 2 * x + a[i + 1][k]) / 4) : p);      // right in front of the lens, water is only a blur
    const out = [], runs = []; let run = []; for (const d of drops) { const l = run[run.length - 1]; if (l && l.t - d.t < 0.035) run.push(d); else { run = [d]; runs.push(run); } }
    if (muzzle && run.length && run[run.length - 1].t < 0.03) run.push({ p: muzzle, v: run[run.length - 1].v, t: 0 });
    for (const r of runs) {
      const id = d => d.seed = d.seed || 1 + Math.random() * 99, rough = d => 0.5 + 0.5 * Math.sin(id(d) * 7.3), end = r[r.length - 1].t === 0 ? 2 : 0, c = i => { const t = r[i].t, e = Math.min(1, (i + 0.5) / 2, (r.length - i - 0.5 + end) / 2); return [196, 222, 238, (150 + 60 * rough(r[i])) * e * Math.exp(-t * 3) * near(r[i].p)]; }, pts = even(even(r.map(d => d.p)));
      if (r.length > 1) out.push(this.ribbon(pts, (i, z) => Math.max((0.0022 + r[i].t * 0.034) * (0.7 + 0.6 * rough(r[i])), 0.5 * z / this.F), c), this.ribbon(pts, (i, z) => Math.max(0.0009 + r[i].t * 0.007 * rough(r[i]), 0.25 * z / this.F), i => { const k = c(i); return [255, 255, 255, k[3] * 0.9]; }));
      for (const d of r) for (let j = 0; j < 7; j++) { const h = n => { const x = Math.sin((id(d) + j * 7.7) * n * 12.9898) * 43758.5; return x - Math.floor(x) - 0.5; }, s = 0.006 + d.t * 0.20; if (h(5) + 0.5 > 0.25 + d.t * 3) continue; out.push(this.speck([d.p[0] - d.v[0] * 0.02 * (j / 7) + h(1) * s, d.p[1] - d.v[1] * 0.02 * (j / 7) + h(2) * s, d.p[2] - d.v[2] * 0.02 * (j / 7) + h(3) * s + d.t * 0.02], Math.max(0.0010 + (h(4) + 0.5) ** 2 * 0.0034, 0.55 * this.screen(d.p)[2] / this.F), [228, 241, 250, (120 + 110 * (h(6) + 0.5)) * near(d.p)])); }
    }
    return out;
  }

  // ---------- the person's walk ----------
  walk(who, dt) {                         // steps follow how far they really moved, forwards or sideways
    const g = this.gait, c = Math.cos(who.facing), s = Math.sin(who.facing), l = g.last || who.p; if (dt > 0) { const x = (who.p[0] - l[0]) / dt, y = (who.p[1] - l[1]) / dt, vx = clamp(x * c + y * s, -2, 2), vy = clamp(-x * s + y * c, -2, 2), k = 1 - Math.exp(-dt * 8); g.f += (vx - g.f) * k; g.s += (vy - g.s) * k; g.step += dt * 2 * Math.PI * Math.hypot(vx, vy) / 1.05; } g.last = [...who.p];
  }
  pose({ p, facing, eyes }) {             // bones: body, head, then thigh, shin, upper arm, forearm on the left and right
    const J = K.JOINTS, g = this.gait, speed = Math.hypot(g.f, g.s), amp = Math.min(1, speed / 0.6), fwd = amp ? g.f / speed : 0, side = amp ? g.s / speed : 0, w = Math.sin(g.step), out = new Float32Array(160);
    const mul = (a, b) => { const o = []; for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) o.push(a[r] * b[4 * c] + a[4 + r] * b[4 * c + 1] + a[8 + r] * b[4 * c + 2] + a[12 + r] * b[4 * c + 3]); return o; };
    const bend = (at, y, x = 0, z = 0) => { const cy = Math.cos(y), sy = Math.sin(y), cx = Math.cos(x), sx = Math.sin(x), cz = Math.cos(z), sz = Math.sin(z), R = [cz * cy, sz * cy, -sy, cz * sy * sx - sz * cx, sz * sy * sx + cz * cx, cy * sx, cz * sy * cx + sz * sx, sz * sy * cx - cz * sx, cy * cx]; return [R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, at[0] - (R[0] * at[0] + R[3] * at[1] + R[6] * at[2]), at[1] - (R[1] * at[0] + R[4] * at[1] + R[7] * at[2]), at[2] - (R[2] * at[0] + R[5] * at[1] + R[8] * at[2]), 1]; };
    const c = Math.cos(facing), s = Math.sin(facing), root = [c, s, 0, 0, -s, c, 0, 0, 0, 0, 1, 0, p[0], p[1], 0.012 * amp * (1 - Math.abs(w)), 1], set = (i, m) => { out.set(m, 16 * i); return m; }, body = set(0, mul(root, bend([0, 0, -0.95], 0.03 * amp * fwd, 0, 0.05 * w * amp * fwd)));
    let up = 0, turn = 0; if (eyes) { const d = [eyes[0] - p[0], eyes[1] - p[1], eyes[2] + 1.62]; up = clamp(Math.atan2(-d[2], Math.hypot(d[0], d[1])), -0.45, 0.75); turn = clamp(K.wrap(Math.atan2(d[1], d[0]) - facing), -0.9, 0.9); } set(1, mul(body, bend(J.neck, up * 0.85, 0, turn)));
    for (const k of [0, 1]) {
      const m = k ? 1 : -1, o = 2 + 4 * k, q = v => [v[0], m * v[1], v[2]], ph = g.step + (k ? Math.PI : 0), sw = Math.sin(ph), lift = Math.max(0, Math.cos(ph)), hip = mul(body, bend(q(J.hip), 0.36 * sw * amp * fwd + 0.10 * lift * amp, -0.20 * sw * amp * side + m * -0.02)); set(o, hip); set(o + 1, mul(hip, bend(q(J.knee), -(0.10 + 0.62 * lift) * amp - 0.03)));
      const arm = mul(body, bend(q(J.shoulder), -0.30 * sw * amp * fwd + 0.04, m * -0.05)); set(o + 2, arm); set(o + 3, mul(arm, bend(q(J.elbow), 0.16 + 0.18 * amp)));
    }
    return out;
  }
};
})();
