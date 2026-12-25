//
// car icon module - implementation
//
// - shapes are drawn in table order, back to front; coordinates are whole
//   pixels at full size with the ground at y 0 and y pointing down, then
//   scaled by CAR_SCALE so the car clears the big number on the dial
// - a polygon may carry a 1 px outline; a disc is x, y and radius; a line is
//   two points
// - an upright, square-backed estate with a stepped roof, roof rails and big
//   tyres - drawn for this project, loosely after the Discovery 3
//

#include "car_icon.h"
#include <math.h>
#include <stdint.h>
#include "gfx.h"

#define CAR_SCALE 0.75f

#define CAR_BODY  GFX_RGB(205, 205, 205)
#define CAR_GLASS GFX_RGB(20, 20, 20)
#define CAR_TYRE  GFX_RGB(28, 28, 28)
#define CAR_RIM   GFX_RGB(150, 150, 150)
#define CAR_TRIM  GFX_RGB(90, 90, 90)
#define CAR_TAIL  GFX_RGB(220, 50, 40)
#define CAR_LAMP  GFX_RGB(255, 230, 150)
#define CAR_EDGE  GFX_WHITE
#define CAR_CUT   GFX_BLACK   // the wheel arches, cut out of the body

#define CAR_PTS_MAX 11

typedef enum {
    CAR_POLY = 0,   // filled, outlined when edge is not 0
    CAR_LINE,       // two points
    CAR_DISC,       // p[0], p[1] centre, p[2] radius
} car_kind_t;

typedef struct {
    uint8_t     kind;
    uint8_t     n;          // corners, for a polygon
    gfx_color_t fill;
    gfx_color_t edge;       // 0 = no outline
    int8_t      p[2 * CAR_PTS_MAX];
} car_shape_t;

#define RECT(x0, y0, x1, y1) { x0, y0, x1, y0, x1, y1, x0, y1 }

// from the side, nose to the right
static const car_shape_t side[] = {
    // the spare on the back door, seen edge on
    { CAR_POLY, 4, CAR_TYRE, CAR_TRIM, RECT(-36, -32, -31, -15) },
    { CAR_LINE, 2, CAR_RIM, 0, { -34, -29, -34, -18 } },
    // body: square tail, the roof a step higher over the back seats, upright
    // windscreen, short flat bonnet
    { CAR_POLY, 11, CAR_BODY, CAR_EDGE,
      { -31, -10, -31, -36, -29, -38, -6, -38, -5, -37, 14, -37, 21, -27, 31, -25, 33, -22,
        33, -11, 31, -9 } },
    // roof rails on three posts
    { CAR_LINE, 2, CAR_TRIM, 0, { -27, -40, 12, -40 } },
    { CAR_LINE, 2, CAR_TRIM, 0, { -25, -40, -25, -38 } },
    { CAR_LINE, 2, CAR_TRIM, 0, { -6, -40, -6, -38 } },
    { CAR_LINE, 2, CAR_TRIM, 0, { 10, -40, 10, -38 } },
    // three side windows, the body colour between them reads as pillars
    { CAR_POLY, 4, CAR_GLASS, 0, RECT(-28, -35, -19, -28) },
    { CAR_POLY, 4, CAR_GLASS, 0, RECT(-17, -35, -4, -28) },
    { CAR_POLY, 4, CAR_GLASS, 0, { -2, -35, 13, -35, 18, -28, -2, -28 } },
    // cladding along the sills, the headlamp
    { CAR_POLY, 4, CAR_TRIM, 0, RECT(-31, -14, 33, -10) },
    { CAR_POLY, 4, CAR_LAMP, 0, RECT(30, -24, 33, -21) },
    // wheels: arch cut out, tyre with an outline, rim, hub
    { CAR_DISC, 0, CAR_CUT, 0, { -19, -9, 11 } },
    { CAR_DISC, 0, CAR_TRIM, 0, { -19, -9, 9 } },
    { CAR_DISC, 0, CAR_TYRE, 0, { -19, -9, 8 } },
    { CAR_DISC, 0, CAR_RIM, 0, { -19, -9, 5 } },
    { CAR_DISC, 0, CAR_TYRE, 0, { -19, -9, 2 } },
    { CAR_DISC, 0, CAR_CUT, 0, { 20, -9, 11 } },
    { CAR_DISC, 0, CAR_TRIM, 0, { 20, -9, 9 } },
    { CAR_DISC, 0, CAR_TYRE, 0, { 20, -9, 8 } },
    { CAR_DISC, 0, CAR_RIM, 0, { 20, -9, 5 } },
    { CAR_DISC, 0, CAR_TYRE, 0, { 20, -9, 2 } },
};

// from behind - tyres are blocks from this side, not circles
static const car_shape_t rear[] = {
    { CAR_POLY, 4, CAR_TYRE, CAR_TRIM, RECT(-23, -11, -14, 0) },
    { CAR_POLY, 4, CAR_TYRE, CAR_TRIM, RECT(14, -11, 23, 0) },
    { CAR_LINE, 2, CAR_TRIM, 0, { -21, -8, -16, -8 } },
    { CAR_LINE, 2, CAR_TRIM, 0, { -21, -5, -16, -5 } },
    { CAR_LINE, 2, CAR_TRIM, 0, { -21, -2, -16, -2 } },
    { CAR_LINE, 2, CAR_TRIM, 0, { 16, -8, 21, -8 } },
    { CAR_LINE, 2, CAR_TRIM, 0, { 16, -5, 21, -5 } },
    { CAR_LINE, 2, CAR_TRIM, 0, { 16, -2, 21, -2 } },
    // body, tall and square, narrowing a little to the roof
    { CAR_POLY, 6, CAR_BODY, CAR_EDGE, { -24, -10, -24, -28, -21, -41, 21, -41, 24, -28, 24, -10 } },
    { CAR_POLY, 4, CAR_GLASS, 0, { -18, -38, 18, -38, 19, -30, -19, -30 } },
    { CAR_POLY, 4, CAR_TRIM, 0, RECT(-24, -14, 24, -10) },    // bumper
    { CAR_POLY, 4, CAR_TAIL, 0, RECT(-24, -27, -21, -17) },   // tall tail lamps
    { CAR_POLY, 4, CAR_TAIL, 0, RECT(21, -27, 24, -17) },
    { CAR_POLY, 4, CAR_TRIM, 0, RECT(-27, -31, -24, -27) },   // mirrors
    { CAR_POLY, 4, CAR_TRIM, 0, RECT(24, -31, 27, -27) },
    // the spare, in the middle of the door
    { CAR_DISC, 0, CAR_TRIM, 0, { 0, -21, 9 } },
    { CAR_DISC, 0, CAR_TYRE, 0, { 0, -21, 8 } },
    { CAR_DISC, 0, CAR_RIM, 0, { 0, -21, 5 } },
    { CAR_DISC, 0, CAR_TYRE, 0, { 0, -21, 2 } },
};

#define CAR_N(a) (sizeof(a) / sizeof((a)[0]))

void car_icon_draw(car_icon_t which, float gx, float gy, float angle_deg) {
    const car_shape_t *shapes = (which == CAR_ICON_REAR) ? rear : side;
    uint32_t count = (which == CAR_ICON_REAR) ? CAR_N(rear) : CAR_N(side);

    // turn and scale in one go: screen = ground point + R * scale * car
    float a = angle_deg * (3.14159265f / 180.0f);
    float c = cosf(a) * CAR_SCALE;
    float s = sinf(a) * CAR_SCALE;

    for (uint32_t i = 0; i < count; i++) {
        const car_shape_t *sh = &shapes[i];
        uint8_t pts = (sh->kind == CAR_POLY) ? sh->n : (uint8_t)((sh->kind == CAR_LINE) ? 2u : 1u);
        float px[CAR_PTS_MAX];
        float py[CAR_PTS_MAX];
        for (uint8_t k = 0; k < pts; k++) {
            float x = (float)sh->p[2 * k];
            float y = (float)sh->p[2 * k + 1];
            px[k] = gx + (x * c) - (y * s);
            py[k] = gy + (x * s) + (y * c);
        }

        if (sh->kind == CAR_POLY) {
            int16_t xy[2 * CAR_PTS_MAX];
            for (uint8_t k = 0; k < pts; k++) {
                xy[2 * k] = (int16_t)lroundf(px[k] * (float)GFX_SUB);
                xy[2 * k + 1] = (int16_t)lroundf(py[k] * (float)GFX_SUB);
            }
            gfx_fill_poly(xy, pts, sh->fill);
            if (sh->edge != 0u) {
                for (uint8_t k = 0; k < pts; k++) {
                    uint8_t j = (uint8_t)((k + 1u) % pts);
                    gfx_line((int16_t)lroundf(px[k]), (int16_t)lroundf(py[k]),
                             (int16_t)lroundf(px[j]), (int16_t)lroundf(py[j]), sh->edge);
                }
            }
        } else if (sh->kind == CAR_LINE) {
            gfx_line((int16_t)lroundf(px[0]), (int16_t)lroundf(py[0]),
                     (int16_t)lroundf(px[1]), (int16_t)lroundf(py[1]), sh->fill);
        } else {
            int16_t r = (int16_t)lroundf((float)sh->p[2] * CAR_SCALE);
            gfx_fill_circle((int16_t)lroundf(px[0]), (int16_t)lroundf(py[0]), r, sh->fill);
        }
    }
}
