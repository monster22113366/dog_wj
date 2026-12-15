#ifndef CONTACT_QP_H
#define CONTACT_QP_H
typedef struct {
  double force[4][3], allocated[6], violation, gap;
  int iterations, qp_status;
} JointCommand;
typedef struct {
  int active[4];
  double frame[4][9], arm[4][3], jac[4][3][3], lo[4][3], hi[4][3];
  double max_normal[4], mu[4], prev[4][3], goal[6];
} ContactQP;
void contact_qp(const ContactQP *p, JointCommand *result);
#endif
