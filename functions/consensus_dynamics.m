function xdot = consensus_dynamics(~, x, L)
% CONSENSUS_DYNAMICS Model dinamika Consensus untuk sistem Drone Swarm.
%
%   xdot = CONSENSUS_DYNAMICS(t, x, L) menghitung laju perubahan state
%   (misalnya ketinggian atau posisi 1D) dari setiap drone berdasarkan
%   hukum kendali terdistribusi tanpa pengendali pusat:
%
%       xdot = -L * x
%
%   Input:
%       ~  - Waktu simulasi (tidak digunakan secara eksplisit, sistem otonom)
%       x  - Vektor kolom state seluruh drone berukuran (N x 1)
%       L  - Laplacian Matrix berukuran (N x N) yang merepresentasikan
%            topologi komunikasi antar drone (L = D - A)
%
%   Output:
%       xdot - Vektor kolom laju perubahan state berukuran (N x 1)

    xdot = -L * x;
end
