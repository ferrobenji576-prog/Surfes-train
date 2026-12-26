/*
 * ============================================================
 *  SURFERS TRAIN - endless runner para PS2 (ps2sdk + gsKit)
 * ============================================================
 *  CONTROLES
 *    Cruceta izquierda / derecha : cambiar de carril
 *    Cruceta abajo               : deslizarse (pasar bajo techos)
 *    X                           : saltar (solo en el suelo)
 *    R1 doble toque              : subir / bajar del patinete
 *    X (en game over)            : reiniciar
 *
 *  FISICA (metros y segundos, paso fijo 60 Hz)
 *    - Gravedad 9.81 m/s^2, salto con v0 = sqrt(2 g h)
 *    - Cambio de carril = resorte amortiguado (K, C)
 *      con agarre reducido en el aire
 *    - Velocidad: empuje que decrece con la velocidad
 *      + arrastre aerodinamico (k v^2)
 *      + rodadura del patinete + friccion al deslizarse
 *    - Aterrizaje con impacto: caer fuerte frena al jugador
 *    - Colisiones por caja (X carril, Y altura, Z profundidad)
 *
 *  COMPILAR EN PS2:   make          (ps2sdk / ps2dev)
 *  PROBAR LOGICA PC:  gcc -DPC_TEST -Wall main.c -o test -lm && ./test
 * ============================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifdef PS2
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <iopcontrol.h>
#include <iopheap.h>
#include <libpad.h>
#include <gsKit.h>
#include <dmaKit.h>
#else
typedef unsigned long long u64;
#endif

/* ---------- Constantes de juego y fisica ---------- */
#define DT                  (1.0f / 60.0f)
#define G                   9.81f

#define LANES               3
#define LANE_W              1.2f
#define MAX_OBJ             96
#define SPAWN_Z             70.0f
#define PLAYER_W            0.6f
#define PLAYER_DEPTH        0.8f

#define STAND_H             1.8f
#define SLIDE_H             0.75f
#define SLIDE_FRAMES        36
#define SLIDE_DECEL         3.0f

#define JUMP_H_FOOT         1.1f
#define JUMP_H_BOARD        1.4f
#define LAND_IMPACT         6.0f     /* m/s de caida a partir de la cual frena */
#define GRIP_AIR            0.35f    /* control lateral en el aire */

#define K_LAT               120.0f   /* rigidez del resorte lateral */
#define C_LAT               22.0f    /* amortiguamiento lateral */

#define V_MAX_FOOT          8.0f
#define V_MAX_BOARD         12.0f
#define ACC_FOOT            2.5f
#define ACC_BOARD           2.0f
#define DRAG_K              0.0015f  /* arrastre ~ k v^2 */
#define ROLL_DECEL          0.15f    /* rodadura del patinete */

#define DOUBLE_TAP_FRAMES   18
#define START_SPEED        4.0f

/* ---------- Camara y proyeccion ---------- */
#define SCREEN_W            640
#define SCREEN_H            448
#define CAM_H               2.6f
#define CAM_BACK            4.0f
#define FOCAL               300.0f
#define HORIZON_Y           170.0f
#define CENTER_X            320.0f

/* ---------- Tipos ---------- */
enum { BTN_LEFT = 1 << 0, BTN_RIGHT = 1 << 1, BTN_UP = 1 << 2,
       BTN_DOWN = 1 << 3, BTN_CROSS = 1 << 4, BTN_R1 = 1 << 5 };

typedef struct {
    unsigned int held;
    unsigned int pressed;   /* flancos: solo en el frame que se presiona */
} Input;

typedef enum { OBJ_BARRIER = 0, OBJ_TRAIN, OBJ_OVERHEAD, OBJ_COIN } ObjType;

typedef struct {
    float w;        /* ancho en X */
    float h0, h1;   /* rango de altura */
    float depth;    /* grosor en Z */
} Dim;

/* Barrera: se salta. Tren: hay que cambiar de carril. Techo: hay que deslizarse. */
static const Dim DIM[] = {
    { 0.9f, 0.0f, 1.0f, 1.0f },   /* OBJ_BARRIER  */
    { 1.1f, 0.0f, 3.6f, 1.0f },   /* OBJ_TRAIN    */
    { 1.3f, 1.3f, 2.3f, 0.6f },   /* OBJ_OVERHEAD */
    { 0.4f, 0.5f, 1.5f, 0.4f },   /* OBJ_COIN     */
};

typedef struct {
    int active;
    ObjType type;
    int lane;
    float z;
} Obj;

typedef struct {
    float x, vx;       /* lateral (m, m/s) */
    float y, vy;       /* altura (m, m/s)  */
    float v;           /* velocidad hacia adelante (m/s) */
    float dist;        /* distancia recorrida (m) */
    int lane;
    int on_board;
    int sliding;
    int slide_t;
    int r1_wait;       /* ventana del doble toque de R1 */
    int alive;
} Player;

/* ---------- Estado global ---------- */
static Obj    objs[MAX_OBJ];
static Player P;
static int    coins;
static int    score;
static float  next_spawn_dist;

/* ============================================================
 *  LOGICA DEL JUGADOR
 * ============================================================ */
static float player_h(void) {
    return P.sliding ? SLIDE_H : STAND_H;
}

static void player_update(const Input *in) {
    if (!P.alive) return;

    /* --- Doble toque de R1: activa / desactiva el patinete --- */
    if (P.r1_wait > 0) P.r1_wait--;
    if (in->pressed & BTN_R1) {
        if (P.r1_wait > 0) {
            P.on_board = !P.on_board;
            P.r1_wait = 0;
        } else {
            P.r1_wait = DOUBLE_TAP_FRAMES;
        }
    }

    /* --- Cambio de carril (discreto, la fisica lo suaviza) --- */
    if ((in->pressed & BTN_LEFT)  && P.lane > 0)          P.lane--;
    if ((in->pressed & BTN_RIGHT) && P.lane < LANES - 1)  P.lane++;

    int grounded = (P.y <= 0.0f);

    /* --- Salto con X --- */
    if ((in->pressed & BTN_CROSS) && grounded && !P.sliding) {
        float h = P.on_board ? JUMP_H_BOARD : JUMP_H_FOOT;
        P.vy = sqrtf(2.0f * G * h);
    }

    /* --- Deslizarse con cruceta abajo --- */
    if ((in->pressed & BTN_DOWN) && grounded && !P.sliding) {
        P.sliding = 1;
        P.slide_t = SLIDE_FRAMES;
    }
    if (P.sliding && --P.slide_t <= 0) P.sliding = 0;

    /* --- Lateral: resorte amortiguado con agarre reducido en el aire --- */
    float grip = grounded ? 1.0f : GRIP_AIR;
    float target = (P.lane - 1) * LANE_W;
    float ax = (K_LAT * (target - P.x) - C_LAT * P.vx) * grip;
    P.vx += ax * DT;
    P.x  += P.vx * DT;

    /* --- Vertical: gravedad e integracion --- */
    P.vy -= G * DT;
    P.y  += P.vy * DT;
    if (P.y <= 0.0f) {
        if (P.vy < -LAND_IMPACT) {
            /* aterrizaje duro: pierdes velocidad */
            P.v *= P.on_board ? 0.80f : 0.88f;
        }
        P.y = 0.0f;
        P.vy = 0.0f;
    }

    /* --- Avance: empuje - arrastre - rodadura - friccion --- */
    float vmax = P.on_board ? V_MAX_BOARD : V_MAX_FOOT;
    float acc  = P.on_board ? ACC_BOARD   : ACC_FOOT;
    float a = acc * (1.0f - P.v / vmax);
    a -= DRAG_K * P.v * P.v;
    if (P.on_board && grounded) a -= ROLL_DECEL;
    if (P.sliding)              a -= SLIDE_DECEL;

    P.v += a * DT;
    if (P.v < 0.0f)   P.v = 0.0f;
    if (P.v > vmax)   P.v = vmax;
    P.dist += P.v * DT;
}

/* ============================================================
 *  MUNDO: OBJETOS, SPAWN Y COLISIONES
 * ============================================================ */
static void spawn(ObjType t, int lane, float z) {
    for (int i = 0; i < MAX_OBJ; i++) {
        if (!objs[i].active) {
            objs[i].active = 1;
            objs[i].type = t;
            objs[i].lane = lane;
            objs[i].z = z;
            return;
        }
    }
}

static void spawn_row(void) {
    int lane = rand() % LANES;
    switch (rand() % 4) {
    case 0:  spawn(OBJ_BARRIER,  lane, SPAWN_Z); break;
    case 1:  spawn(OBJ_TRAIN,    lane, SPAWN_Z); break;
    case 2:  spawn(OBJ_OVERHEAD, lane, SPAWN_Z); break;
    default:
        for (int k = 0; k < 4; k++) spawn(OBJ_COIN, lane, SPAWN_Z + k * 2.0f);
        break;
    }
    /* monedas extra en otro carril, a veces */
    if (rand() % 3 == 0) {
        int other = (lane + 1 + rand() % 2) % LANES;
        for (int k = 0; k < 3; k++) spawn(OBJ_COIN, other, SPAWN_Z + 4.0f + k * 2.0f);
    }
}

static void check_collisions(void) {
    float py0 = P.y;
    float py1 = P.y + player_h();

    for (int i = 0; i < MAX_OBJ; i++) {
        Obj *o = &objs[i];
        if (!o->active) continue;

        const Dim *d = &DIM[o->type];

        /* Eje Z: solapamiento de profundidades */
        float half_depth = d->depth * 0.5f + PLAYER_DEPTH * 0.5f;
        if (fabsf(o->z) > half_depth) continue;

        /* Eje X: solapamiento lateral */
        float ox = (o->lane - 1) * LANE_W;
        if (fabsf(P.x - ox) > (PLAYER_W + d->w) * 0.5f) continue;

        /* Eje Y: solapamiento de alturas */
        if (!(py0 < d->h1 && py1 > d->h0)) continue;

        if (o->type == OBJ_COIN) {
            coins++;
            o->active = 0;
        } else {
            P.alive = 0;
        }
    }
}

static void world_update(void) {
    float dz = P.v * DT;
    for (int i = 0; i < MAX_OBJ; i++) {
        if (!objs[i].active) continue;
        objs[i].z -= dz;
        if (objs[i].z < -4.0f) objs[i].active = 0;
    }

    if (P.dist >= next_spawn_dist) {
        spawn_row();
        next_spawn_dist = P.dist + 14.0f + (float)(rand() % 8);
    }

    check_collisions();
    score = (int)P.dist + coins * 10;
}

static void game_reset(void) {
    memset(objs, 0, sizeof(objs));
    memset(&P, 0, sizeof(P));
    P.lane  = 1;
    P.v     = START_SPEED;
    P.alive = 1;
    coins = 0;
    score = 0;
    next_spawn_dist = 20.0f;
}

/* ============================================================
 *  RENDER (gsKit en PS2; no-op en PC)
 * ============================================================ */
#ifdef PS2
static GSGLOBAL *gsGlobal;
static char padbuf[256] __attribute__((aligned(64)));
#endif

static u64 rgb(unsigned r, unsigned g, unsigned b) {
#ifdef PS2
    return GS_SETREG_RGBAQ(r, g, b, 0x80, 0x00);
#else
    return ((u64)r << 16) | ((u64)g << 8) | b;
#endif
}

static void draw_rect(float x0, float y0, float x1, float y1, u64 c) {
#ifdef PS2
    gsKit_prim_sprite(gsGlobal, x0, y0, x1, y1, 1.0f, c);
#else
    (void)x0; (void)y0; (void)x1; (void)y1; (void)c;
#endif
}

/* Proyeccion perspectiva: mundo (X lateral, Y altura, Z adelante) -> pantalla */
static int project(float wx, float wy, float wz, float *sx, float *sy) {
    float depth = wz + CAM_BACK;
    if (depth < 0.3f) return 0;
    float s = FOCAL / depth;
    *sx = CENTER_X + wx * s;
    *sy = HORIZON_Y + (CAM_H - wy) * s;
    return 1;
}

/* Caja vertical (objeto o jugador) */
static void draw_box(float wx, float w, float wy0, float wy1, float wz, u64 c) {
    float x0, y0, x1, y1;
    if (!project(wx - w * 0.5f, wy1, wz, &x0, &y0)) return;
    if (!project(wx + w * 0.5f, wy0, wz, &x1, &y1)) return;
    draw_rect(x0, y0, x1, y1, c);
}

/* Franja plana sobre el piso (rieles, lineas de carril) */
static void draw_floor_strip(float xc, float w, float z0, float z1, u64 c) {
    float xs[4], ys[4];
    float xa = xc - w * 0.5f, xb = xc + w * 0.5f;
    if (!project(xa, 0, z0, &xs[0], &ys[0])) return;
    if (!project(xb, 0, z0, &xs[1], &ys[1])) return;
    if (!project(xa, 0, z1, &xs[2], &ys[2])) return;
    if (!project(xb, 0, z1, &xs[3], &ys[3])) return;

    float minx = xs[0], maxx = xs[0], miny = ys[0], maxy = ys[0];
    for (int i = 1; i < 4; i++) {
        if (xs[i] < minx) minx = xs[i];
        if (xs[i] > maxx) maxx = xs[i];
        if (ys[i] < miny) miny = ys[i];
        if (ys[i] > maxy) maxy = ys[i];
    }
    draw_rect(minx, miny, maxx, maxy, c);
}

static void render(void) {
#ifdef PS2
    u64 bg = P.alive ? rgb(30, 40, 70) : rgb(90, 20, 20);
    gsKit_clear(gsGlobal, bg);
#endif

    /* Cielo y piso */
    draw_rect(0, 0, SCREEN_W, HORIZON_Y, rgb(70, 120, 200));
    draw_rect(0, HORIZON_Y, SCREEN_W, SCREEN_H, rgb(60, 60, 70));

    /* Rieles y lineas de carril con scroll segun la distancia */
    float phase = fmodf(P.dist, 6.0f);
    for (int lane_edge = 0; lane_edge < 2; lane_edge++) {
        float xc = (lane_edge == 0) ? -LANE_W * 0.5f : LANE_W * 0.5f;
        for (int k = 0; k < 14; k++) {
            float z0 = k * 6.0f - phase;
            if (z0 < 0.3f) continue;
            draw_floor_strip(xc, 0.1f, z0, z0 + 3.0f, rgb(230, 230, 230));
        }
    }

    /* Objetos: de lejos a cerca */
    for (int b = 7; b >= 0; b--) {
        for (int i = 0; i < MAX_OBJ; i++) {
            Obj *o = &objs[i];
            if (!o->active || o->z < 0.0f) continue;
            int zb = (int)(o->z / 10.0f);
            if (zb > 7) zb = 7;
            if (zb != b) continue;

            const Dim *d = &DIM[o->type];
            float ox = (o->lane - 1) * LANE_W;
            u64 col;
            switch (o->type) {
            case OBJ_BARRIER:  col = rgb(210, 60, 60);  break;
            case OBJ_TRAIN:    col = rgb(60, 90, 210);  break;
            case OBJ_OVERHEAD: col = rgb(230, 140, 40); break;
            default:           col = rgb(250, 200, 40); break;
            }
            draw_box(ox, d->w, d->h0, d->h1, o->z, col);
        }
    }

    /* Jugador (z = 0) */
    if (P.on_board) {
        draw_box(P.x, 0.9f, P.y - 0.06f, P.y, 0.0f, rgb(150, 90, 40));
    }
    draw_box(P.x, 0.6f, P.y, P.y + player_h(), 0.0f, rgb(40, 200, 255));

    /* HUD: barra de distancia y luz de patinete */
    float bar = fminf(P.dist, 1000.0f) * 0.3f;
    draw_rect(10, 10, 10 + bar, 22, rgb(255, 255, 255));
    if (P.on_board) draw_rect(600, 10, 620, 30, rgb(80, 255, 80));
}

/* ============================================================
 *  PLATAFORMA: PS2 (init, pad, present) / PC (stub)
 * ============================================================ */
static void platform_init(void) {
#ifdef PS2
    SifInitRpc(0);
    while (!SifIopReset("", 0)) { }
    while (!SifIopSync()) { }
    SifInitRpc(0);
    SifLoadFileInit();
    SifInitIopHeap();
    SifLoadModule("rom0:SIO2MAN", 0, NULL);
    SifLoadModule("rom0:PADMAN", 0, NULL);
    padInit(0);
    padPortOpen(0, 0, padbuf);

    gsGlobal = gsKit_init_global();
    dmaKit_init(D_CTRL_RELE_OFF, D_CTRL_MFD_OFF, D_CTRL_STS_UNSPEC,
                D_CTRL_STD_OFF, D_CTRL_RCYC_8, 1 << DMA_CHANNEL_GIF);
    dmaKit_chan_init(DMA_CHANNEL_GIF);
    gsKit_init_screen(gsGlobal);
    gsKit_mode_switch(gsGlobal, GS_ONESHOT);
#endif
}

static void platform_read_input(Input *in) {
    static unsigned int prev = 0;
    unsigned int h = 0;
#ifdef PS2
    struct padButtonStatus b;
    if (padRead(0, 0, &b) != 0) {
        unsigned int raw = 0xffff ^ b.btns;   /* activo en bajo */
        if (raw & PAD_LEFT)  h |= BTN_LEFT;
        if (raw & PAD_RIGHT) h |= BTN_RIGHT;
        if (raw & PAD_UP)    h |= BTN_UP;
        if (raw & PAD_DOWN)  h |= BTN_DOWN;
        if (raw & PAD_CROSS) h |= BTN_CROSS;
        if (raw & PAD_R1)    h |= BTN_R1;
    }
#endif
    in->held    = h;
    in->pressed = h & ~prev;
    prev = h;
}

static void platform_present(void) {
#ifdef PS2
    gsKit_queue_exec(gsGlobal);
    gsKit_sync_flip(gsGlobal);
#endif
}

/* ============================================================
 *  MAIN
 * ============================================================ */
#ifdef PC_TEST
static Input press(unsigned int b) { Input i = { b, b }; return i; }

int main(void) {
    srand(1);
    game_reset();

    float max_y = 0.0f, max_v = 0.0f;
    for (int f = 0; f < 1800 && P.alive; f++) {
        Input in = { 0, 0 };
        if (f == 5 || f == 12)   in = press(BTN_R1);      /* doble toque: patinete ON */
        if (f == 120)            in = press(BTN_CROSS);   /* salto */
        if (f == 300)            in = press(BTN_LEFT);
        if (f == 420)            in = press(BTN_RIGHT);
        if (f == 600)            in = press(BTN_DOWN);    /* deslizarse */
        if (f == 900)            in = press(BTN_CROSS);

        player_update(&in);
        world_update();

        if (P.y > max_y) max_y = P.y;
        if (P.v > max_v) max_v = P.v;
        if (f % 300 == 0)
            printf("f=%4d dist=%7.2f m  v=%5.2f m/s  y=%4.2f  monedas=%d  patinete=%d\n",
                   f, P.dist, P.v, P.y, coins, P.on_board);
    }

    printf("---\n");
    printf("Resultado: %s\n", P.alive ? "sigue vivo" : "choco");
    printf("Distancia: %.1f m | Monedas: %d | Score: %d\n", P.dist, coins, score);
    printf("Altura maxima de salto: %.2f m | Velocidad maxima: %.2f m/s\n", max_y, max_v);
    return 0;
}

#else

int main(void) {
    srand(12345);
    platform_init();
    game_reset();

    while (1) {
        Input in;
        platform_read_input(&in);

        if (!P.alive) {
            if (in.pressed & BTN_CROSS) game_reset();   /* X reinicia */
        } else {
            player_update(&in);
            world_update();
        }

        render();
        platform_present();
    }
    return 0;
}
#endif
