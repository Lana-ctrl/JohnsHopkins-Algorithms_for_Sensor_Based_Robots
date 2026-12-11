function tx = solveTx(RA, tA, RB, tB, RX)

N = size(RA, 3);

C = [];
d = [];

for i = 1:N

    RAi = RA(:,:,i);
    tAi = tA(:,i);
    tBi = tB(:,i);

    C = [C;
        RAi - eye(3)];

    d = [d;
        RX*tBi - tAi];

end

tx = C \ d;

end