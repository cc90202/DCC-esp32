const names = [
  "Funzione generica",
  "Luci di testa",
  "Luci interne",
  "Luce cabina",
  "Suono motore",
  "Suono",
  "Annuncio stazione",
  "Manovra",
  "Inerzia disattivata",
  "Gancio automatico",
  "Generatore fumo",
  "Pantografo",
  "Abbaglianti",
  "Campana",
  "Tromba",
  "Fischio",
  "Porte",
  "Ventilatore",
  "Carico carbone",
  "Maiusc",
  "Destinazione",
];
const extraNames = [
  "Stridio freni",
  "Braccio gru su/giù",
  "Gancio gru su/giù",
  "Luce rodiggio",
  "Rotazione gru",
  "Scarico vapore",
  "Radio di bordo",
  "Rumore aggancio",
  "Giunto rotaia",
  "Diesel +",
  "Diesel −",
  "Fischietto capotreno",
  "Urto respingenti",
  "Luce cabina 2",
  "Rifornimento acqua",
  "Rumore in curva",
  "Rumore scambio",
  "Valvola di sicurezza",
  "Bruciatore a olio",
  "Caricatore carbone",
  "Freno dinamico",
  "Compressore",
  "Scarico aria",
  "Freno a mano",
  "Pompa aria",
  "Pompa acqua",
  "Interruttore generale",
  "Ditch light",
  "Mars light",
  "Gyralight",
  "Rule 17",
  "Lampeggiante rotante",
  "Focolare",
  "Radiatore olio",
  "Sabbiera",
  "Spurgo caldaia",
  "Freno automatico",
  "Luci di manovra",
  "Luce banco guida",
  "Iniettore",
  "Diesel ausiliario",
  "Luci rosse di coda",
  "Effetto Doppler",
  "Fischio breve",
  "Pompa olio",
  "Riscaldamento",
  "Dinamo",
  "Pompa gasolio",
  "Invertitore di marcia",
  "Compressore ausiliario",
  "Prelubrificazione",
  "Avviso Sifa",
  "Tacca elettrica",
  "Illuminazione",
  "Gancio elettrico",
  "Sinistra",
  "Destra",
  "Su",
  "Giù",
  "Rotazione oraria",
  "Rotazione antioraria",
  "Sinistra/destra",
  "Su/giù",
  "Cambio modalità",
  "Luci testa e coda",
  "Scintilla pantografo",
  "Sabbiatura",
  "Rimozione scorie",
  "Luce sala macchine",
  "Saldatura",
  "Fuoco",
  "Luce edificio",
  "Lanterna scambio",
  "Luci svizzere",
  "Luci parcheggio",
  "Numero treno",
  "Indicatore destinazione",
  "Luce gradini",
  "Lampada da tavolo",
  "Muto",
  "Volume +",
  "Volume −",
  "Fischio lungo",
  "Scarico cilindro",
  "Soffiante ausiliaria",
  "Griglia oscillante",
  "Musica",
  "Ventilatore forte",
  "Annuncio guasto",
  "Tromba acuta",
  "Tromba grave",
  "Tromba bitonale",
  "Rotazione struttura",
  "Spazzaneve su/giù",
  "Alza gancio",
  "Abbassa gancio",
  "Alza braccio",
  "Abbassa braccio",
  "Estendi braccio",
  "Ritira braccio",
  "Turbina spazzaneve",
  "Aggancio",
  "Sgancio",
  "Pantografo cabina 1",
  "Pantografo cabina 2",
  "Spegni luci lato 1",
  "Spegni luci lato 2",
  "Scintilla commutatore",
  "Fischio avanti",
  "Fischio indietro",
  "Fischio arresto",
  "Fischio passaggio a livello",
  "Stop tram",
  "Freno locomotiva",
  "Freno treno",
  "Rilascio freno",
  "Treno in transito",
  "Cambia suono",
  "Strobo",
  "Luci di classe",
  "Tergicristallo",
  "Slittamento ruote",
];
names.push(...extraNames);
const codes = names.map((_, i) => (i < 128 ? i : i + 64));
// Integer pixel primitives. Each icon is stored as 24 rows of three bytes.
function icon(id) {
  const data = new Uint8Array(72);
  function dot(x, y, c = 1) {
    if (x < 0 || x > 23 || y < 0 || y > 23) throw Error([id, x, y]);
    const i = y * 3 + (x >> 3),
      mask = 128 >> x % 8;
    if (c) data[i] |= mask;
    else data[i] &= ~mask;
  }
  function rect(x, y, w, h, c = 1) {
    for (let j = y; j < y + h; j++)
      for (let i = x; i < x + w; i++) dot(i, j, c);
  }
  function path(...points) {
    for (let i = 0; i < points.length - 2; i += 2) {
      const [x, y, a, b] = points.slice(i, i + 4),
        n = Math.max(Math.abs(a - x), Math.abs(b - y));
      for (let j = 0; j <= n; j++)
        rect(
          Math.round(x + ((a - x) * j) / n),
          Math.round(y + ((b - y) * j) / n),
          2,
          2,
        );
    }
  }
  function disc(x, y, r, c = 1) {
    for (let a = -r; a <= r; a++)
      for (let b = -r; b <= r; b++)
        if (a * a + b * b <= r * r) dot(x + a, y + b, c);
  }
  function rays() {
    path(4, 4, 6, 6);
    rect(11, 1, 2, 4);
    path(18, 6, 20, 4);
  }
  function wave(x) {
    path(x, 7, x + 2, 10, x + 2, 13, x, 16);
  }
  function lamp() {
    rect(2, 6, 6, 12);
    rect(6, 8, 4, 8);
    rect(4, 8, 3, 8, 0);
  }
  function stamp(base, x = 0, y = 0, size = 24) {
    const bytes = icon(base);
    for (let a = 0; a < 24; a++)
      for (let b = 0; b < 24; b++)
        if (bytes[b * 3 + (a >> 3)] & (128 >> a % 8))
          dot(x + Math.floor((a * size) / 24), y + Math.floor((b * size) / 24));
  }
  function arrow(x, y, dx, dy, both = false) {
    const a = Math.sign(dx),
      b = Math.sign(dy);
    function head(u, v, s) {
      path(
        u - s * a * 4 + b * 4,
        v - s * b * 4 + a * 4,
        u,
        v,
        u - s * a * 4 - b * 4,
        v - s * b * 4 - a * 4,
      );
    }
    path(x, y, x + dx, y + dy);
    head(x + dx, y + dy, 1);
    if (both) head(x, y, -1);
  }
  function ring(x, y, r) {
    disc(x, y, r);
    disc(x, y, r - 2, 0);
  }
  function bolt(x, y) {
    path(x + 6, y, x, y + 7, x + 7, y + 6, x + 1, y + 13);
  }
  function drop(x, y) {
    disc(x, y + 5, 3);
    path(x, y, x - 2, y + 4, x, y + 1, x + 2, y + 4);
  }
  function badge(ch) {
    rect(14, 13, 10, 11, 0);
    const font = {
      1: "26227",
      2: "71747",
      "+": "02720",
      "-": "00700",
      "!": "22202",
      A: "25755",
      D: "65556",
      P: "65644",
      S: "74717",
      T: "72222",
      "×": "55255",
      "=": "07070",
    };
    Array.from(font[ch]).forEach((r, j) => {
      for (let i = 0; i < 3; i++)
        if (r & (4 >> i)) rect(16 + i * 2, 14 + j * 2, 2, 2);
    });
  }
  function turn(left) {
    ring(11, 11, 8);
    rect(left ? 0 : 12, 0, 12, 12, 0);
    if (left) path(12, 4, 5, 4, 9, 0, 5, 4, 9, 8);
    else path(10, 4, 17, 4, 13, 0, 17, 4, 13, 8);
  }
  function hook() {
    path(6, 1, 6, 9, 10, 13, 10, 17, 7, 20, 4, 20, 1, 17, 1, 14);
    rect(4, 5, 6, 3);
  }
  function boom() {
    path(1, 21, 1, 16, 10, 3, 12, 5, 5, 17, 5, 21);
    rect(0, 20, 12, 3);
  }
  function brake() {
    ring(11, 11, 7);
    path(3, 4, 1, 8, 1, 15, 3, 19);
    path(19, 4, 21, 8, 21, 15, 19, 19);
  }
  function pump() {
    path(1, 6, 12, 6, 12, 16, 1, 16, 1, 6);
    rect(4, 9, 2, 6);
    rect(5, 11, 11, 2);
    rect(6, 2, 2, 4);
  }
  function spark(x, y) {
    rect(x - 5, y, 11, 2);
    rect(x, y - 5, 2, 11);
    path(x - 3, y - 3, x + 3, y + 3);
    path(x - 3, y + 3, x + 3, y - 3);
  }
  function snow() {
    path(2, 11, 12, 11);
    path(4, 6, 10, 16);
    path(4, 16, 10, 6);
    ring(7, 11, 7);
  }
  function sound(base) {
    stamp(base, 0, 5, 16);
    wave(16);
    path(19, 4, 22, 9, 22, 14, 19, 19);
  }
  function headlight() {
    disc(11, 5, 3);
    disc(4, 17, 3);
    disc(18, 17, 3);
  }
  function crane(base, dir) {
    base();
    arrow(18, dir === -1 ? 19 : 3, 0, dir === -1 ? -16 : 16, dir === 0);
  }
  function grains() {
    for (const [x, y] of [
      [6, 13],
      [11, 14],
      [16, 13],
      [3, 18],
      [8, 19],
      [13, 18],
      [19, 19],
    ])
      rect(x, y, 2, 2);
  }
  switch (id) {
    case 0:
      rect(6, 3, 3, 18);
      rect(6, 3, 13, 3);
      rect(6, 10, 10, 3);
      break;
    case 1:
      lamp();
      path(12, 7, 20, 3);
      rect(12, 11, 10, 2);
      path(12, 15, 20, 19);
      break;
    case 2:
      rays();
      rect(2, 9, 20, 11);
      for (let x = 4; x < 20; x += 6) rect(x, 11, 4, 6, 0);
      break;
    case 3:
      rays();
      path(2, 20, 2, 9, 16, 9, 20, 15, 20, 20, 2, 20);
      path(10, 9, 10, 16, 20, 16);
      rect(5, 12, 3, 5);
      break;
    case 4:
      path(
        4,
        9,
        7,
        6,
        15,
        6,
        15,
        9,
        18,
        9,
        18,
        16,
        15,
        16,
        15,
        19,
        7,
        19,
        4,
        16,
        4,
        9,
      );
      rect(8, 2, 7, 2);
      rect(10, 4, 2, 2);
      rect(1, 10, 2, 6);
      rect(21, 9, 2, 9);
      break;
    case 5:
      rect(2, 9, 5, 6);
      for (let i = 0; i < 6; i++) rect(6 + i, 9 - i, 1, 6 + 2 * i);
      wave(14);
      path(17, 3, 21, 9, 21, 14, 17, 20);
      break;
    case 6:
      rect(2, 8, 7, 7);
      path(8, 8, 16, 3, 16, 18, 8, 13);
      path(5, 14, 7, 20, 10, 20, 8, 15);
      wave(19);
      break;
    case 7:
      rect(4, 10, 14, 7);
      rect(4, 5, 9, 7);
      rect(6, 7, 5, 4, 0);
      rect(15, 7, 2, 4);
      rect(2, 15, 19, 2);
      disc(7, 18, 2);
      disc(16, 18, 2);
      rect(1, 21, 22, 1);
      break;
    case 8:
      path(2, 17, 3, 11, 7, 7, 15, 7, 19, 10, 21, 17);
      disc(11, 16, 2);
      path(11, 15, 15, 11);
      path(3, 20, 20, 3);
      break;
    case 9:
      path(1, 11, 6, 11, 6, 6, 12, 6, 12, 9);
      path(21, 11, 16, 11, 16, 16, 10, 16, 10, 13);
      rect(3, 8, 2, 8);
      rect(19, 8, 2, 8);
      break;
    case 10:
      rect(5, 14, 10, 3);
      rect(7, 17, 6, 5);
      disc(8, 10, 2);
      disc(12, 6, 3);
      disc(18, 5, 4);
      break;
    case 11:
      rect(2, 20, 20, 2);
      path(6, 19, 17, 11, 8, 4);
      path(5, 3, 18, 3);
      rect(1, 0, 22, 1);
      break;
    case 12:
      lamp();
      for (let y = 5; y <= 17; y += 4) rect(12, y, 10, 2);
      break;
    case 13:
      path(3, 17, 6, 14, 7, 7, 10, 4, 13, 4, 16, 7, 17, 14, 20, 17, 3, 17);
      rect(11, 1, 2, 4);
      rect(10, 20, 4, 2);
      break;
    case 14:
      path(2, 10, 9, 10, 17, 5, 17, 18, 9, 13, 2, 13, 2, 10);
      rect(1, 8, 2, 8);
      rect(20, 8, 2, 8);
      break;
    case 15:
      disc(8, 14, 7);
      disc(8, 14, 3, 0);
      rect(10, 7, 12, 6);
      rect(14, 7, 3, 3, 0);
      path(11, 4, 10, 1);
      path(17, 4, 19, 1);
      break;
    case 16:
      for (let x of [3, 13]) {
        path(x, 20, x, 3, x + 6, 3, x + 6, 20, x, 20);
        rect(x + 3, 7, 2, 5);
      }
      break;
    case 17:
      for (let i = 0; i < 4; i++) {
        const x = [8, 18, 15, 5][i],
          y = [5, 8, 18, 15][i];
        disc(x, y, 4);
        path(x - 1, y - 1, 11, 11);
      }
      disc(11, 11, 3, 0);
      disc(11, 11, 1);
      break;
    case 18:
      path(4, 18, 18, 4, 21, 7, 18, 10, 15, 7);
      path(2, 14, 8, 12, 11, 15, 9, 21, 2, 21, 2, 14);
      disc(15, 20, 2);
      disc(20, 20, 2);
      disc(18, 16, 2);
      break;
    case 19:
      path(2, 12, 11, 3, 20, 12, 15, 12, 15, 20, 7, 20, 7, 12, 2, 12);
      break;
    case 20:
      rect(5, 2, 2, 5);
      rect(17, 2, 2, 5);
      path(1, 6, 21, 6, 21, 18, 1, 18, 1, 6);
      rect(4, 9, 6, 2);
      rect(4, 14, 5, 2);
      path(12, 12, 18, 12);
      path(15, 9, 18, 12, 15, 15);
      break;
    case 21:
      sound(57);
      break;
    case 22:
      crane(boom, 0);
      break;
    case 23:
      crane(hook, 0);
      break;
    case 24:
      rays();
      ring(6, 15, 5);
      ring(17, 15, 5);
      rect(5, 14, 14, 2);
      break;
    case 25:
      stamp(80, 7, 0, 16);
      boom();
      break;
    case 26:
      stamp(10, 7, 0, 16);
      pump();
      rect(5, 19, 15, 2);
      break;
    case 27:
      path(3, 7, 15, 7, 15, 21, 3, 21, 3, 7);
      rect(5, 1, 2, 7);
      rect(6, 10, 7, 4);
      rect(6, 17, 7, 2);
      wave(19);
      break;
    case 28:
      sound(9);
      break;
    case 29:
      ring(11, 8, 7);
      rect(0, 17, 10, 3);
      rect(13, 17, 11, 3);
      rect(2, 20, 6, 3);
      rect(15, 20, 6, 3);
      break;
    case 30:
    case 31:
      stamp(4);
      badge(id === 30 ? "+" : "-");
      break;
    case 32:
      stamp(15, 0, 0, 18);
      path(12, 11, 18, 11, 21, 16, 18, 21, 10, 21, 8, 18);
      break;
    case 33:
      rect(1, 10, 21, 3);
      rect(8, 6, 3, 11);
      rect(13, 6, 3, 11);
      rays();
      break;
    case 34:
      stamp(3);
      badge("2");
      break;
    case 35:
      path(2, 21, 2, 3, 16, 3, 16, 8);
      drop(16, 12);
      break;
    case 36:
      path(3, 21, 3, 14, 6, 8, 11, 4, 17, 2);
      path(10, 21, 10, 15, 13, 11, 17, 9);
      wave(19);
      break;
    case 37:
      path(3, 21, 3, 2);
      path(8, 21, 8, 2);
      path(8, 17, 17, 4);
      wave(19);
      break;
    case 38:
      rect(2, 18, 20, 3);
      rect(10, 12, 4, 6);
      rect(6, 9, 12, 3);
      rays();
      break;
    case 39:
      stamp(91, 0, 1, 20);
      drop(19, 12);
      break;
    case 40:
      rect(1, 13, 21, 2);
      rect(1, 20, 21, 2);
      for (let x = 2; x < 20; x += 5) path(x, 14, x + 3, 19);
      disc(8, 8, 3);
      disc(15, 9, 2);
      break;
    case 41:
      brake();
      bolt(8, 5);
      break;
    case 42:
      pump();
      ring(18, 11, 4);
      rect(2, 20, 20, 2);
      break;
    case 43:
      rect(1, 9, 8, 6);
      path(10, 9, 19, 4);
      rect(12, 11, 11, 2);
      path(10, 13, 19, 18);
      break;
    case 44:
      brake();
      rect(10, 6, 3, 11);
      rect(6, 10, 11, 3);
      break;
    case 45:
      pump();
      wave(18);
      break;
    case 46:
      pump();
      drop(19, 2);
      break;
    case 47:
      ring(12, 13, 9);
      rect(7, 2, 10, 7, 0);
      rect(10, 1, 4, 12);
      break;
    case 48:
      disc(6, 10, 4);
      disc(17, 10, 4);
      path(4, 16, 1, 20);
      path(18, 16, 21, 20);
      break;
    case 49:
      ring(7, 11, 6);
      ring(16, 11, 6);
      disc(6, 11, 2);
      break;
    case 50:
      turn(false);
      disc(11, 12, 3);
      break;
    case 51:
      stamp(1, 0, 0, 16);
      rect(9, 15, 2, 8);
      path(14, 15, 21, 15, 17, 22);
      break;
    case 52:
      rays();
      path(5, 19, 7, 10, 15, 10, 17, 19);
      rect(3, 19, 18, 3);
      rect(11, 13, 2, 5);
      break;
    case 53:
      stamp(91, 4, 5, 16);
      path(2, 21, 2, 6, 6, 2, 16, 2, 20, 6, 20, 21, 2, 21);
      break;
    case 54:
      for (let x = 2; x < 16; x += 4) rect(x, 4, 2, 15);
      rect(2, 6, 14, 2);
      rect(2, 15, 14, 2);
      drop(19, 11);
      break;
    case 55:
      path(2, 2, 20, 2, 13, 10, 9, 10, 2, 2);
      grains();
      break;
    case 56:
      stamp(45, 0, 0, 16);
      arrow(18, 8, 0, 12);
      rect(2, 21, 12, 2);
      break;
    case 57:
      brake();
      rect(9, 7, 5, 9);
      break;
    case 58:
      disc(4, 11, 3);
      disc(19, 11, 3);
      path(8, 5, 14, 5, 8, 17, 14, 17);
      break;
    case 59:
      rays();
      path(1, 19, 5, 10, 17, 10, 21, 19, 1, 19);
      rect(6, 13, 5, 3);
      disc(15, 15, 1);
      break;
    case 60:
      path(1, 5, 10, 5, 15, 10, 10, 15, 1, 15, 1, 5);
      rect(15, 10, 7, 2);
      drop(17, 15);
      break;
    case 61:
      stamp(4);
      badge("A");
      break;
    case 62:
      ring(5, 13, 5);
      ring(18, 13, 5);
      disc(5, 13, 1);
      disc(18, 13, 1);
      break;
    case 63:
      sound(15);
      arrow(2, 4, 11, 0);
      break;
    case 64:
      stamp(15, 0, 5, 18);
      rect(16, 3, 6, 3);
      break;
    case 65:
      pump();
      drop(19, 14);
      break;
    case 66:
      for (let x = 3; x < 20; x += 7) path(x, 17, x + 2, 12, x, 8, x + 2, 3);
      rect(1, 20, 22, 2);
      break;
    case 67:
      ring(9, 12, 8);
      bolt(6, 5);
      rect(18, 10, 5, 4);
      break;
    case 68:
      pump();
      badge("D");
      break;
    case 69:
      arrow(2, 6, 18, 0);
      arrow(20, 16, -18, 0);
      break;
    case 70:
      stamp(42);
      badge("A");
      break;
    case 71:
      drop(6, 6);
      arrow(12, 11, 9, 0);
      break;
    case 72:
      stamp(6);
      badge("S");
      break;
    case 73:
      bolt(2, 4);
      path(10, 20, 14, 20, 14, 14, 18, 14, 18, 8, 22, 8);
      break;
    case 74:
      ring(11, 9, 7);
      rect(8, 15, 7, 3);
      rect(9, 20, 5, 2);
      path(8, 9, 11, 12, 14, 9);
      break;
    case 75:
      stamp(9, 0, 4, 16);
      bolt(15, 4);
      break;
    case 76:
      arrow(21, 11, -20, 0);
      break;
    case 77:
      arrow(1, 11, 20, 0);
      break;
    case 78:
      arrow(11, 21, 0, -20);
      break;
    case 79:
      arrow(11, 1, 0, 20);
      break;
    case 80:
      turn(false);
      break;
    case 81:
      turn(true);
      break;
    case 82:
      arrow(1, 11, 20, 0, true);
      break;
    case 83:
      arrow(11, 1, 0, 20, true);
      break;
    case 84:
      stamp(69);
      disc(4, 6, 3);
      disc(19, 16, 3);
      break;
    case 85:
      stamp(7, 3, 2, 18);
      disc(2, 12, 2);
      ring(20, 12, 3);
      break;
    case 86:
      stamp(11);
      spark(17, 7);
      break;
    case 87:
      grains();
      ring(11, 6, 5);
      rect(2, 22, 20, 2);
      break;
    case 88:
      stamp(18, 0, 1, 16);
      grains();
      break;
    case 89:
      rays();
      stamp(4, 3, 6, 18);
      break;
    case 90:
      spark(15, 9);
      path(1, 21, 10, 12);
      rect(8, 20, 15, 2);
      break;
    case 91:
      path(
        10,
        21,
        5,
        19,
        3,
        14,
        5,
        8,
        8,
        12,
        11,
        1,
        18,
        9,
        19,
        15,
        16,
        20,
        10,
        21,
      );
      drop(11, 12);
      break;
    case 92:
      path(1, 10, 11, 1, 21, 10);
      path(4, 9, 4, 21, 18, 21, 18, 9);
      rect(8, 11, 7, 6);
      break;
    case 93:
      path(4, 2, 18, 2, 18, 16, 4, 16, 4, 2);
      rect(11, 16, 2, 7);
      path(7, 13, 14, 6);
      break;
    case 94:
      headlight();
      ring(18, 17, 5);
      break;
    case 95:
      stamp(1);
      badge("P");
      break;
    case 96:
      rect(5, 2, 2, 20);
      rect(11, 2, 2, 20);
      rect(1, 7, 16, 2);
      rect(1, 14, 16, 2);
      badge("1");
      break;
    case 97:
      stamp(20);
      rect(5, 19, 2, 5);
      rect(17, 19, 2, 5);
      break;
    case 98:
      rays();
      path(1, 20, 7, 20, 7, 15, 14, 15, 14, 10, 21, 10);
      break;
    case 99:
      path(3, 12, 7, 3, 15, 3, 19, 12, 3, 12);
      rect(11, 13, 2, 8);
      rect(6, 20, 12, 2);
      break;
    case 100:
      stamp(5, 0, 3, 18);
      path(14, 8, 22, 16);
      path(14, 16, 22, 8);
      break;
    case 101:
    case 102:
      stamp(5);
      badge(id === 101 ? "+" : "-");
      break;
    case 103:
      stamp(15, 0, 5, 18);
      rect(5, 2, 18, 3);
      break;
    case 104:
      pump();
      drop(8, 15);
      break;
    case 105:
      stamp(17);
      badge("A");
      break;
    case 106:
      arrow(2, 5, 18, 0, true);
      for (let x = 2; x < 22; x += 4) rect(x, 13, 2, 9);
      rect(2, 16, 19, 2);
      break;
    case 107:
      disc(5, 18, 4);
      disc(17, 15, 4);
      path(8, 18, 8, 6, 20, 3, 20, 15);
      path(8, 8, 20, 5);
      break;
    case 108:
      sound(17);
      break;
    case 109:
      stamp(6);
      badge("!");
      break;
    case 110:
    case 111:
      stamp(14, 0, 2, 17);
      arrow(18, id === 110 ? 18 : 4, 0, id === 110 ? -14 : 14);
      break;
    case 112:
      stamp(14, 0, 0, 14);
      stamp(14, 8, 10, 14);
      break;
    case 113:
      stamp(80, 4, 0, 16);
      rect(3, 16, 18, 4);
      rect(1, 21, 22, 2);
      break;
    case 114:
      crane(snow, 0);
      break;
    case 115:
    case 116:
      crane(hook, id === 115 ? -1 : 1);
      break;
    case 117:
    case 118:
      crane(boom, id === 117 ? -1 : 1);
      break;
    case 119:
    case 120:
      boom();
      arrow(id === 119 ? 10 : 21, 13, id === 119 ? 11 : -11, 0);
      break;
    case 121:
      snow();
      path(14, 4, 21, 4, 21, 19, 14, 19);
      break;
    case 122:
      stamp(9);
      arrow(1, 4, 8, 0);
      arrow(21, 4, -8, 0);
      break;
    case 123:
      stamp(9);
      arrow(9, 4, -8, 0);
      arrow(13, 4, 8, 0);
      break;
    case 124:
    case 125:
      stamp(11);
      badge(id === 124 ? "1" : "2");
      break;
    case 126:
    case 127:
      stamp(1);
      path(2, 20, 18, 2);
      badge(id === 126 ? "1" : "2");
      break;
    case 192:
      stamp(47, 0, 4, 16);
      spark(17, 6);
      break;
    case 193:
    case 194:
      stamp(15, 0, 6, 18);
      arrow(id === 193 ? 4 : 20, 5, id === 193 ? 16 : -16, 0);
      break;
    case 195:
      stamp(15, 0, 5, 18);
      rect(15, 2, 8, 8);
      break;
    case 196:
      stamp(15, 0, 5, 18);
      path(14, 1, 21, 8);
      path(14, 8, 21, 1);
      break;
    case 197:
      stamp(62);
      badge("T");
      break;
    case 198:
      brake();
      stamp(7, 6, 6, 12);
      break;
    case 199:
      brake();
      badge("T");
      break;
    case 200:
      brake();
      path(2, 21, 20, 2);
      break;
    case 201:
      stamp(7, 6, 3, 18);
      for (let y = 7; y <= 17; y += 5) rect(1, y, 7, 2);
      break;
    case 202:
      stamp(5, 0, 0, 17);
      arrow(4, 18, 15, 0, true);
      break;
    case 203:
      spark(6, 7);
      spark(17, 16);
      break;
    case 204:
      headlight();
      rect(5, 10, 14, 2);
      break;
    case 205:
      path(2, 4, 20, 4, 22, 19, 0, 19, 2, 4);
      path(7, 19, 13, 10);
      path(8, 7, 17, 13);
      break;
    case 206:
      stamp(29);
      path(4, 14, 1, 11);
      path(18, 14, 21, 11);
      rect(0, 20, 24, 4, 0);
      break;
    default:
      throw Error("Unknown railway icon " + id);
  }
  return data;
}

const icons = codes.map(icon);
if (typeof module !== "undefined") module.exports = { codes, names, icons };
