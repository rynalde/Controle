// Ponte mínima entre o Rust e a API C do MuJoCo (uma junta deslizante em z).
#include <mujoco/mujoco.h>
#include <stdio.h>
#include <stdlib.h>

typedef struct { mjModel* m; mjData* d; } Lev;

Lev* lev_new(const char* xml) {
  char err[1000] = "";
  mjModel* m = mj_loadXML(xml, 0, err, sizeof err);
  if (!m) { fprintf(stderr, "MuJoCo: %s\n", err); return 0; }
  Lev* h = malloc(sizeof *h);
  h->m = m;
  h->d = mj_makeData(m);
  mj_forward(m, h->d);
  return h;
}

void lev_free(Lev* h) { mj_deleteData(h->d); mj_deleteModel(h->m); free(h); }

double lev_timestep(Lev* h) { return h->m->opt.timestep; }
double lev_mass(Lev* h) { return h->m->body_mass[1]; }

// força aerodinâmica em z [N] aplicada durante n passos
void lev_step(Lev* h, double fz, int n) {
  for (int i = 0; i < n; i++) { h->d->qfrc_applied[0] = fz; mj_step(h->m, h->d); }
}

void lev_state(Lev* h, double* z, double* vz) { *z = h->d->qpos[0]; *vz = h->d->qvel[0]; }

void lev_reset(Lev* h, double z) {
  mj_resetData(h->m, h->d);
  h->d->qpos[0] = z;
  mj_forward(h->m, h->d);
}
