# Self-hosting: docker build -t nitro-coast . && docker run -d -p 8080:80 nitro-coast
FROM nginx:1.27-alpine
COPY nginx.conf /etc/nginx/conf.d/default.conf
COPY nginx-headers.conf /etc/nginx/nginx-headers.conf
COPY index.html credits.html sw.js manifest.webmanifest boot.jpg og-image.jpg CREDITS.md /usr/share/nginx/html/
COPY art /usr/share/nginx/html/art
COPY js /usr/share/nginx/html/js
COPY vendor /usr/share/nginx/html/vendor
COPY fonts /usr/share/nginx/html/fonts
COPY icons /usr/share/nginx/html/icons
COPY models /usr/share/nginx/html/models
COPY music /usr/share/nginx/html/music
RUN rm -f /usr/share/nginx/html/models/assets.js && sh /usr/share/nginx/html/music/update.sh && nginx -t
HEALTHCHECK --interval=30s --timeout=3s CMD wget -q -O /dev/null http://127.0.0.1/ || exit 1
