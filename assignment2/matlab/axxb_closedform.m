% E_bc = E_bh * X * E_sc
% E_bh1 * X * E_sc1 = E_bh2 * X * E_sc2

% inv(E_bh2) * E_bh1 * X * E_sc1 = X * E_sc2

% inv(E_bh2) * E_bh1 * X = X * E_sc2 * inv(E_sc1)
% A * X = X * B
% A = inv(E_bh2) * E_bh1
% B = E_sc2 * inv(E_sc1)

function X = axxb_closedform(e_bh, e_sc)

% e_bh row = [tx ty tz qx qy qz qw] we need the t 
% for row 1 
t_bh1 = e_bh(1, 1:3)';
q_bh1 = [e_bh(1,7) e_bh(1,4:6)];
R_bh1 = quat2rotm(q_bh1);
E_bh1 = [R_bh1 t_bh1; 0 0 0 1];

% for row 2 
t_bh2 = e_bh(2, 1:3)';
q_bh2 = [e_bh(2,7) e_bh(2,4:6)];
R_bh2 = quat2rotm(q_bh2);
E_bh2 = [R_bh2 t_bh2; 0 0 0 1];

% for row 3
t_bh3 = e_bh(3, 1:3)';
q_bh3 = [e_bh(3,7) e_bh(3,4:6)];
R_bh3 = quat2rotm(q_bh3);
E_bh3 = [R_bh3 t_bh3; 0 0 0 1];

% cam 1 measurement
t_sc1 = e_sc(1, 1:3)';
q_sc1 = [e_sc(1,7) e_sc(1,4:6)];
R_sc1 = quat2rotm(q_sc1);
E_sc1 = [R_sc1 t_sc1; 0 0 0 1];

% cam 2 measurement  
t_sc2 = e_sc(2, 1:3)';
q_sc2 = [e_sc(2,7) e_sc(2,4:6)];
R_sc2 = quat2rotm(q_sc2);
E_sc2 = [R_sc2 t_sc2; 0 0 0 1];

% cam 3 measurement 
t_sc3 = e_sc(3, 1:3)';
q_sc3 = [e_sc(3,7) e_sc(3,4:6)];
R_sc3 = quat2rotm(q_sc3);
E_sc3 = [R_sc3 t_sc3; 0 0 0 1];

% compute 1 with 3 and 1 with 2 and so on not each with each other 
A1 = inv(E_bh2) * E_bh1;
B1 = E_sc2 * inv(E_sc1);

A2 = inv(E_bh3) * E_bh1;
B2 = E_sc3 * inv(E_sc1);

% Solve rotation Rx -- extract the rotation matrices from A1, B1, A2 and B2
RA1 = A1(1:3, 1:3);
RB1 = B1(1:3, 1:3);
RA2 = A2(1:3, 1:3);
RB2 = B2(1:3, 1:3);

LA1 = logm(RA1);
LB1 = logm(RB1);
LA2 = logm(RA2);
LB2 = logm(RB2);

% special skew-symmetric structure, we pick them out    
alpha1 = [LA1(3,2);
    LA1(1,3);
    LA1(2,1)];

beta1 = [LB1(3,2);
    LB1(1,3);
    LB1(2,1)];

% now for the second movement 
alpha2 = [LA2(3,2);
    LA2(1,3);
    LA2(2,1)];

beta2 = [LB2(3,2);
    LB2(1,3);
    LB2(2,1)];

% 3x3 matrices from the two rotation-vector pairs
M_alpha = [alpha1 alpha2 cross(alpha1, alpha2)];
M_beta  = [beta1 beta2 cross(beta1, beta2)];

%Solve for the rotation part of X
RX = M_alpha / M_beta;

% now we do the translation part so tx (RA tX + tA = RX tB + tX)
tA1 = A1(1:3, 4);
tB1 = B1(1:3, 4);
tA2 = A2(1:3, 4);
tB2 = B2(1:3, 4);

C = [RA1 - eye(3);
    RA2 - eye(3)];

d = [RX*tB1 - tA1;
    RX*tB2 - tA2];

tX = C \ d;

% Combine rotation and translation
X = [RX tX;
    0 0 0 1]