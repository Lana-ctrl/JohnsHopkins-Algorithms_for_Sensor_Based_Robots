function X = axxb(e_bh, e_sc)

N = size(e_bh, 1);

E_bh_all = zeros(4,4,N);
E_sc_all = zeros(4,4,N);

for i = 1:N

    t_bh = e_bh(i,1:3)';
    q_bh = [e_bh(i,7) e_bh(i,4:6)];
    R_bh = quat2rotm(q_bh);

    E_bh_all(:,:,i) = [R_bh t_bh;
        0 0 0 1];

    t_sc = e_sc(i,1:3)';
    q_sc = [e_sc(i,7) e_sc(i,4:6)];
    R_sc = quat2rotm(q_sc);

    E_sc_all(:,:,i) = [R_sc t_sc;
        0 0 0 1];
end

% Use measurement 1 as the reference
E_bh1 = E_bh_all(:,:,1);
E_sc1 = E_sc_all(:,:,1);

numMotions = N - 1;

RA = zeros(3,3,numMotions);
RB = zeros(3,3,numMotions);

tA = zeros(3,numMotions);
tB = zeros(3,numMotions);

alphas = zeros(3,numMotions);
betas  = zeros(3,numMotions);

for i = 2:N

    E_bhi = E_bh_all(:,:,i);
    E_sci = E_sc_all(:,:,i);

    A = inv(E_bhi) * E_bh1;
    B = E_sci * inv(E_sc1);

    k = i - 1;

    % Separate rotation and translation
    RA(:,:,k) = A(1:3,1:3);
    tA(:,k)   = A(1:3,4);

    RB(:,:,k) = B(1:3,1:3);
    tB(:,k)   = B(1:3,4);

    % Convert rotations to rotation vectors
    LA = logm(RA(:,:,k));
    LB = logm(RB(:,:,k));

    alphas(:,k) = [LA(3,2);
        LA(1,3);
        LA(2,1)];

    betas(:,k) = [LB(3,2);
        LB(1,3);
        LB(2,1)];

end

% Solve AX = XB
RX = solveRx(alphas, betas);
tX = solveTx(RA, tA, RB, tB, RX);

% final hand-eye transformation
X = [RX tX;
    0 0 0 1];

end