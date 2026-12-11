function Rx = solveRx(alphas, betas)

N = size(alphas, 2);

M = zeros(3,3);

for i = 1:N
    alpha = alphas(:, i);
    beta = betas(:, i);

    M = M + beta * alpha';
end

Rx = (M' * M)^(-1/2) * M';

end