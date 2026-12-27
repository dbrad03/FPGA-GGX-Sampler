// Written by hdl/gen/shade.py: the port words of the blocks, without their tags.
// Every field is signed, so one that cannot be negative has a zero on top.
package pt_ports_pkg;

  typedef struct packed {
    logic [16:0] index;
    logic [10:0] j;
    logic [10:0] i;
  } pt_camera_in_t;

  typedef struct packed {
    logic [16:0] index;
    logic [10:0] j;
    logic [10:0] i;
    logic [2:0][17:0] d;
  } pt_camera_out_t;

  typedef struct packed {
    logic [2:0][24:0] L;
    logic [2:0][17:0] thr;
    logic [1:0] last;
    logic [1:0] flat;
    logic [24:0] invd;
    logic [2:0][17:0] d;
    logic [2:0][23:0] o;
  } pt_miss_in_t;

  typedef struct packed {
    logic [18:0] a2;
    logic [18:0] alpha;
    logic [2:0][23:0] p;
    logic [2:0][17:0] thr;
    logic [2:0][24:0] L;
    logic [1:0] live;
  } pt_miss_out_t;

  typedef struct packed {
    logic [2:0][24:0] L;
    logic [2:0][17:0] thr;
    logic [2:0][24:0] c;
    logic [11:0] ng_b;
    logic [11:0] ng_a;
    logic [11:0] n2b;
    logic [11:0] n2a;
    logic [11:0] n1b;
    logic [11:0] n1a;
    logic [11:0] n0b;
    logic [11:0] n0a;
    logic [13:0] v;
    logic [13:0] u;
    logic [24:0] t;
    logic [2:0][17:0] d;
    logic [2:0][17:0] at;
  } pt_hit_in_t;

  typedef struct packed {
    logic [2:0][24:0] L;
    logic [2:0][12:0] ng;
    logic [2:0][17:0] n;
    logic [2:0][20:0] p;
  } pt_hit_out_t;

  typedef struct packed {
    logic [1:0] two;
    logic [16:0] index;
    logic [23:0] key;
    logic [2:0][17:0] d;
    logic [2:0][12:0] ng;
    logic [2:0][17:0] n;
    logic [2:0][23:0] p;
  } pt_aim_in_t;

  typedef struct packed {
    logic [1:0] matte;
    logic [16:0] start;
    logic [32:0] seed;
    logic [2:0][23:0] o;
    logic [2:0][17:0] wo;
    logic [2:0][17:0] y;
    logic [2:0][17:0] x;
  } pt_aim_out_t;

  typedef struct packed {
    logic [1:0] matte;
    logic [1:0] two;
    logic [17:0] a2;
    logic [2:0][17:0] f0;
    logic [2:0][17:0] base;
    logic [2:0][17:0] thr;
    logic [2:0][17:0] wo;
    logic [2:0][12:0] ng;
    logic [2:0][17:0] n;
    logic [2:0][17:0] y;
    logic [2:0][17:0] x;
    logic [16:0] w1;
    logic [16:0] w0;
  } pt_bounce_in_t;

  typedef struct packed {
    logic [1:0] live;
    logic [2:0][17:0] d;
    logic [2:0][17:0] thr;
  } pt_bounce_out_t;

  typedef struct packed {
    logic [4:0] paths;
    logic [12:0] n;
    logic [2:0][28:0] got;
    logic [2:0][28:0] mean;
  } pt_blend_in_t;

  typedef struct packed {
    logic [2:0][8:0] rgb;
    logic [12:0] n;
    logic [2:0][28:0] mean;
  } pt_blend_out_t;

endpackage
