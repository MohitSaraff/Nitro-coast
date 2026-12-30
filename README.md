# Nitro Coast

An open-world racing game that runs in the browser. One generated island with a beach city, snowy passes, highways and desert, 20+ races, police chases, supercars and a radio station. Airliners and a helicopter circle overhead; police react to sustained speeds above 270 km/h and pursue if you hit a patrol car. Made by [Shivansh](https://github.com/Shivxnshjasathi).

It is a static site: no backend, no accounts and no build step. Any web host can serve it.

## Play on your own computer

```bash
cd endless_snow_rally
python3 -m http.server 8765
# open http://localhost:8765
```

Opening `index.html` with a double click also works, but needs internet for the engine files.

## Controls

| | Keyboard | Controller | Phone |
|---|---|---|---|
| Steer | A D or arrows | Left stick | Slide pad, arrows or tilt |
| Throttle / brake | W / S | RT / LT | GAS / BRAKE |
| Drift | Space | A | DRIFT |
| Nitro | Shift | X | Bolt button |
| Camera / back on the road | C / R | Y / B | Buttons at the top right |
| Start a race | Enter | D-pad up | Tap the race card |
| Map | M | View | Tap the small map |
| Next song | E | RB | Tap the song |

**Controls** in the menu changes the touch layout, button size and sensitivity, and gives any controller button a new job.

## Add songs

Put the files in `music/`, then run `sh music/update.sh`. The radio shuffles everything in that folder.

## Add cars

- **Just for you:** open **Garage → Add a car** and drop in a `.glb`. It stays in that browser.
- **For every player:** put the `.glb` in `models/supercars/` and add an entry to `models/supercars/cars.json`. `"garage": true` makes it drivable, otherwise it drives in traffic and races. Check that the licence allows public use, and add the author to `CREDITS.md`.

## Put it online

| Host | How |
|---|---|
| Cloudflare Pages (free, no traffic limit) | `npx wrangler pages deploy . --project-name nitro-coast` |
| Netlify | Drop the folder on <https://app.netlify.com/drop> |
| Vercel | `npx vercel --prod` |
| GitHub Pages | See below |
| Your own server | `docker build -t nitro-coast . && docker run -d -p 8080:80 nitro-coast` |

Caching and security headers are set in `_headers` (Cloudflare, Netlify), `vercel.json` and `nginx.conf`. If you change one, change the others too.

### GitHub Pages, step by step

1. Create an empty **public** repository called `nitro-coast` at <https://github.com/new>.
2. Run this in the game folder:

   ```bash
   git init -b main
   git config http.postBuffer 524288000
   git add .
   git commit -m "Nitro Coast"
   git remote add origin https://github.com/Shivxnshjasathi/nitro-coast.git
   git push -u origin main
   ```

3. In the repository open **Settings → Pages**. Under **Branch** pick `main` and `/ (root)`, then **Save**.
4. After a minute or two the game is at <https://shivxnshjasathi.github.io/nitro-coast/>.

To update it later: `git add -A && git commit -m "Update" && git push`.

GitHub Pages ignores `_headers`, which only means browsers check for new files more often. It has a soft limit of 100 GB of traffic a month. If the game gets popular, Cloudflare Pages has no such limit.

**Using another address?** Change the canonical link, `og:url` and `og:image` near the top of `index.html`. Social sites need the full address to show the picture.

**With every later deploy** that changes models, textures, artwork or `vendor/`, raise `VERSION` in `sw.js`. Players then get the new files.

## What is in the folder

| Path | What it is |
|---|---|
| `index.html` | The game: page, styles, shaders and code |
| `js/` | World generator, city, driving physics, car loader |
| `models/` | Cars, people, buildings, skies, textures |
| `music/`, `fonts/`, `icons/`, `art/` | Songs, typeface, app icons, loading pictures |
| `vendor/` | Engine files (three.js and helpers), pinned versions |
| `sw.js`, `manifest.webmanifest` | Offline play and "install as an app" |
| `credits.html`, `CREDITS.md` | Authors and licences |
| `models/assets.js` | Only for playing from disk, never downloaded by web players. Rebuild with `python3 models/make-offline.py` |

## Speed

The game measures each device once and picks Low, Medium, High or Ultra. While playing it lowers the resolution first and then effects to stay smooth, and settles on an even 30 FPS if a device cannot hold more. Players can override all of it in **Settings**.

Handy address flags: `?q=low` (or `medium`, `high`, `ultra`), `?touch`, `?seed=123` for a certain island, `?nosw` to skip offline storage, `?skip` to jump past the title screen.
