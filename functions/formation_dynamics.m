function xdot = formation_dynamics(~, x, L, ref)
% FORMATION_DYNAMICS Model dinamika Formation Control untuk sistem Drone Swarm.
%
%   xdot = FORMATION_DYNAMICS(t, x, L, ref) menghitung laju perubahan posisi
%   setiap drone agar mencapai dan mempertahankan formasi target secara
%   terdistribusi:
%
%       e    = x - ref
%       xdot = -L * e
%
%   Input:
%       ~   - Waktu simulasi (tidak digunakan secara eksplisit, sistem otonom)
%       x   - Vektor kolom posisi saat ini dari seluruh drone berukuran (N x 1)
%       L   - Laplacian Matrix berukuran (N x N) (atau versi termodifikasi
%             untuk Strong Formation Control dengan Leader)
%       ref - Vektor kolom posisi target/referensi formasi berukuran (N x 1)
%
%   Output:
%       xdot - Vektor kolom laju perubahan posisi berukuran (N x 1)

    e = x - ref;
    xdot = -L * e;
end
