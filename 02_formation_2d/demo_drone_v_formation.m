%% Flagship Demo: Animasi Formasi V 5-Drone (Leader-Follower) + Live Error Plot
% Studi Kasus: Lima quadcopter otonom bergerak dari posisi acak menuju
% formasi V aerodinamis (Strong Formation Control) dengan Drone 1 sebagai
% Leader di ujung formasi, serta koordinasi lateral antar sayap.
%
% Fitur:
%   - Pure MATLAB (ode45 + interp1 + standard plotting), tanpa toolbox tambahan
%   - Panel Kiri : Animasi 2D ruang gerak drone, jejak lintasan, & tautan komunikasi
%   - Panel Kanan: Grafik real-time norma Formation Error ||e(t)||_2 (meter)
%   - Otomatis mengekspor GIF animasi & snapshot resolusi tinggi ke folder assets/

clear; clc; close all;

% Tambahkan folder functions/ ke MATLAB path secara otomatis
scriptDir = fileparts(mfilename('fullpath'));
rootDir   = fileparts(scriptDir);
addpath(fullfile(rootDir, 'functions'));

%% Konfigurasi Topologi Komunikasi & Formasi V (5 Drone)
% Topologi Directed Spanning Tree berakar di Drone 1 (Leader) + koordinasi sayap:
%   - Drone 1 (Leader) : mengunci langsung ke target puncak V
%   - Drone 2 & 3      : mengikuti Drone 1 dan saling menyelaraskan (sayap dalam)
%   - Drone 4 & 5      : mengikuti Drone 2 & 3 dan saling menyelaraskan (sayap luar)
L = [
     1,  0,  0,  0,  0;   % Drone 1 (Leader)
    -1,  2, -1,  0,  0;   % Drone 2 (Sayap Kiri Dalam)
    -1, -1,  2,  0,  0;   % Drone 3 (Sayap Kanan Dalam)
     0, -1,  0,  2, -1;   % Drone 4 (Sayap Kiri Luar)
     0,  0, -1, -1,  2    % Drone 5 (Sayap Kanan Luar)
];

% Daftar pasangan komunikasi aktif untuk visualisasi garis tautan
commLinks = [1 2; 1 3; 2 3; 2 4; 3 5; 4 5];

% Posisi awal acak 5 drone di ruang 2D (meter)
x0 = [ 2.0;  1.0; 18.0;  3.5; 17.0];
y0 = [ 2.0; 11.0;  3.0; 15.0; 14.0];

% Koordinat target Formasi V (meter)
%   Urutan: [D1(Puncak), D2(Kiri Dalam), D3(Kanan Dalam), D4(Kiri Luar), D5(Kanan Luar)]
x_ref = [10.0;  8.0; 12.0;  6.0; 14.0];
y_ref = [13.0; 10.0; 10.0;  7.0;  7.0];
vOrder = [4 2 1 3 5]; % Urutan garis bentuk huruf V

%% Integrasi Numerik (ode45) & Resampling Seragam (interp1)
tspan = [0 10];
[t_ode, x_ode] = ode45(@(t, x) formation_dynamics(t, x, L, x_ref), tspan, x0);
[~,     y_ode] = ode45(@(t, y) formation_dynamics(t, y, L, y_ref), t_ode, y0);

nFrames = 80;
t_anim  = linspace(tspan(1), tspan(2), nFrames)';
x_anim  = interp1(t_ode, x_ode, t_anim, 'pchip');
y_anim  = interp1(t_ode, y_ode, t_anim, 'pchip');

% Hitung norma error formasi total ||e(t)||_2 pada setiap frame (meter)
err_x = x_anim - x_ref';
err_y = y_anim - y_ref';
err_norm = sqrt(sum(err_x.^2 + err_y.^2, 2));

%% Pengaturan Figur Animasi Dual-Panel
colors = [
    0.85 0.10 0.10;  % Drone 1 (Leader) - Merah
    0.00 0.45 0.74;  % Drone 2 - Biru
    0.20 0.65 0.32;  % Drone 3 - Hijau
    0.93 0.55 0.10;  % Drone 4 - Oranye
    0.49 0.18 0.56   % Drone 5 - Ungu
];
droneNames = {'D1 (Leader)', 'D2', 'D3', 'D4', 'D5'};

fig = figure('Color', 'w', 'Position', [80, 90, 1280, 560], ...
             'Name', 'Demo Formasi V 5-Drone Swarm');
if exist('theme', 'file')
    theme(fig, 'light');
end

% --- Panel Kiri: Ruang Gerak 2D ---
ax1 = subplot(1, 2, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on'); axis(ax1, 'equal');
xlim(ax1, [0 20]); ylim(ax1, [0 17]);
xlabel(ax1, 'Posisi X (m)', 'FontSize', 10);
ylabel(ax1, 'Posisi Y (m)', 'FontSize', 10);

% Target Formasi V (garis putus-putus & penanda target)
hTargetV = plot(ax1, x_ref(vOrder), y_ref(vOrder), '--', 'Color', [0.65 0.65 0.65], 'LineWidth', 1.8);
plot(ax1, x_ref, y_ref, 'x', 'Color', [0.4 0.4 0.4], 'MarkerSize', 9, 'LineWidth', 1.6);
hInit = plot(ax1, x0, y0, 'ok', 'MarkerFaceColor', 'w', 'MarkerSize', 6, 'LineWidth', 1.2);

% Inisialisasi objek grafis dinamis (tautan komunikasi, jejak, penanda drone, label)
hLinks = gobjects(size(commLinks, 1), 1);
for k = 1:size(commLinks, 1)
    hLinks(k) = plot(ax1, [NaN NaN], [NaN NaN], ':', 'Color', [0.25 0.55 0.80], 'LineWidth', 1.4);
end

hTrails  = gobjects(5, 1);
hMarkers = gobjects(5, 1);
hLabels  = gobjects(5, 1);
for i = 1:5
    hTrails(i) = plot(ax1, x_anim(1, i), y_anim(1, i), '-', 'Color', colors(i, :), 'LineWidth', 1.6);
    if i == 1
        hMarkers(i) = plot(ax1, x_anim(1, i), y_anim(1, i), 'p', 'Color', 'k', ...
                           'MarkerFaceColor', colors(i, :), 'MarkerSize', 14, 'LineWidth', 1.0);
    else
        hMarkers(i) = plot(ax1, x_anim(1, i), y_anim(1, i), 'o', 'Color', 'k', ...
                           'MarkerFaceColor', colors(i, :), 'MarkerSize', 9, 'LineWidth', 1.0);
    end
    hLabels(i) = text(ax1, x_anim(1, i) + 0.35, y_anim(1, i) + 0.35, droneNames{i}, ...
                      'FontSize', 8.5, 'FontWeight', 'bold', 'Color', colors(i, :));
end
legend(ax1, [hInit, hTargetV, hLinks(1), hMarkers(1), hMarkers(2)], ...
       {'Posisi Awal', 'Target Formasi V', 'Tautan Komunikasi', 'Leader (D1)', 'Follower (D2-D5)'}, ...
       'Location', 'southoutside', 'Orientation', 'horizontal', 'NumColumns', 3, 'FontSize', 8.5);

% --- Panel Kanan: Live Formation Error ---
ax2 = subplot(1, 2, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
xlim(ax2, [tspan(1) tspan(2)]);
ylim(ax2, [0 ceil(err_norm(1) * 1.1)]);
xlabel(ax2, 'Waktu (detik)', 'FontSize', 10);
ylabel(ax2, 'Norma Error Formasi, ||e(t)||_2 (m)', 'FontSize', 10);
title(ax2, 'Konvergensi Error Formasi (Real-Time)', 'FontSize', 11, 'FontWeight', 'bold');

yline(ax2, 0.2, '--g', 'Batas Konvergen (0.2 m)', 'LineWidth', 1.4, ...
      'LabelHorizontalAlignment', 'right', 'FontSize', 8.5);
hErrLine = plot(ax2, t_anim(1), err_norm(1), '-', 'Color', [0.00 0.45 0.74], 'LineWidth', 2.4);
hErrDot  = plot(ax2, t_anim(1), err_norm(1), 'o', 'Color', 'k', ...
                'MarkerFaceColor', [0.85 0.10 0.10], 'MarkerSize', 8);
hErrText = text(ax2, tspan(2)*0.52, err_norm(1)*0.88, '', ...
                'FontSize', 10, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.96 0.97 1.0], 'EdgeColor', [0.7 0.75 0.85], 'Margin', 5);

sgtitle('Simulasi Strong Formation Control: 5-Drone Swarm Formasi V', ...
        'FontSize', 13, 'FontWeight', 'bold');

%% Jalankan Animasi & Ekspor GIF ke assets/
assetsDir = fullfile(rootDir, 'assets');
if ~exist(assetsDir, 'dir')
    mkdir(assetsDir);
end
gifPath = fullfile(assetsDir, 'drone_v_formation.gif');

for k = 1:nFrames
    % Perbarui garis tautan komunikasi antar drone
    for c = 1:size(commLinks, 1)
        u = commLinks(c, 1);
        v = commLinks(c, 2);
        set(hLinks(c), 'XData', [x_anim(k, u), x_anim(k, v)], ...
                       'YData', [y_anim(k, u), y_anim(k, v)]);
    end

    % Perbarui lintasan, posisi, dan label tiap drone
    for i = 1:5
        set(hTrails(i),  'XData', x_anim(1:k, i), 'YData', y_anim(1:k, i));
        set(hMarkers(i), 'XData', x_anim(k, i),   'YData', y_anim(k, i));
        set(hLabels(i),  'Position', [x_anim(k, i) + 0.35, y_anim(k, i) + 0.35, 0]);
    end
    title(ax1, sprintf('Ruang Gerak 2D Drone Swarm (t = %.2f detik)', t_anim(k)), ...
          'FontSize', 11, 'FontWeight', 'bold');

    % Perbarui grafik live error
    set(hErrLine, 'XData', t_anim(1:k), 'YData', err_norm(1:k));
    set(hErrDot,  'XData', t_anim(k),   'YData', err_norm(k));
    set(hErrText, 'String', sprintf('Waktu: %.2f s\nError ||e||_2: %.2f m', ...
                                    t_anim(k), err_norm(k)));

    drawnow;

    % Simpan frame ke file GIF
    frame = getframe(fig);
    im    = frame2im(frame);
    [imind, cm] = rgb2ind(im, 256);
    if k == 1
        imwrite(imind, cm, gifPath, 'gif', 'LoopCount', Inf, 'DelayTime', 0.06);
    elseif k == nFrames
        imwrite(imind, cm, gifPath, 'gif', 'WriteMode', 'append', 'DelayTime', 1.5);
    else
        imwrite(imind, cm, gifPath, 'gif', 'WriteMode', 'append', 'DelayTime', 0.06);
    end
end

% Simpan snapshot frame akhir resolusi tinggi
pngPath = fullfile(assetsDir, 'drone_v_formation_final.png');
exportgraphics(fig, pngPath, 'Resolution', 200);
fprintf('Animasi GIF disimpan di : %s\n', gifPath);
fprintf('Snapshot PNG disimpan di: %s\n', pngPath);
