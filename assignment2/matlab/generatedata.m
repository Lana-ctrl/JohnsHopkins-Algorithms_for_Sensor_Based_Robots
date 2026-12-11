function [e_bh, e_sc, X] = generatedata(N)
E_bc = [eye(3) [1; 0; 0]; 0 0 0 1];

X = randSE3();

e_bh = [];
e_sc = [];

for i = 1:N
    % Now that you have X and E_bc
    % TODO: Generate a random E_bh, you can use rotm2quat to convert
    E_bh = randSE3();
    t_bh = E_bh(1:3, 4);
    R_bh = E_bh(1:3, 1:3);
    % the rotation matrix to a quaternion (be careful because it
    % outputs in the format [qw, qx, qy, qz]) and append the
    % transformation to e_bh
    q_bh = rotm2quat(R_bh);
    e_bh = [e_bh;t_bh' q_bh(2) q_bh(3) q_bh(4) q_bh(1)];
    E_sc = inv(X) * inv(E_bh) * E_bc;
    % Now that you have X, E_bc and E_bh
    % TODO: Find E_sc and append the transformation to e_sc
    t_sc = E_sc(1:3, 4);
    R_sc = E_sc(1:3, 1:3);
     % no we turn it into quat
    q_sc = rotm2quat(R_sc);
    e_sc = [e_sc; t_sc' q_sc(2) q_sc(3) q_sc(4) q_sc(1)];
end


% Generate a random SE3 transformation
function Rt = randSE3()

% TODO: Generate a random rotation matrix
angles = 2*pi*rand(1,3);
R = eul2rotm(angles);  %eul2rotm takes those angles and does all the sine/cosine math internally to produce rotation matrix

% TODO: Generate a random translation
% T =
t = rand(3,1);
Rt = [ R t; 0 0 0 1];
end
end

