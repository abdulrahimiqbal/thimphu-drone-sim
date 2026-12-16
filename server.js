// Thimphu drone flight simulator: serves the 3D simulator, its data and three.js.
const path = require('path');
const express = require('express');
const compression = require('compression');

const app = express();
const PORT = Number(process.env.PORT) || 3000;
const VERSION = (process.env.RAILWAY_GIT_COMMIT_SHA || 'dev').slice(0, 7);

app.disable('x-powered-by');
app.use(compression()); // JSON and scripts; images are already compressed
app.use((req, res, next) => { res.set('X-Content-Type-Options', 'nosniff'); next(); });

app.get('/api/health', (req, res) => res.json({ ok: true, version: VERSION }));

app.use('/vendor/three', express.static(path.join(__dirname, 'node_modules', 'three', 'build'), { maxAge: '30d', immutable: true }));
app.use('/data', express.static(path.join(__dirname, 'public', 'data'), { maxAge: '1h' }));
app.use(express.static(path.join(__dirname, 'public'), { maxAge: 0 }));

app.listen(PORT, () => console.log(`Thimphu drone simulator listening on :${PORT} (${VERSION})`));
