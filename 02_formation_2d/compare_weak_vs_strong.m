%% Perbandingan Weak vs. Strong Formation Control 2D (4-Drone Swarm)
% Studi Kasus: Empat quadcopter otonom membentuk formasi persegi 2m x 2m
% di ruang 2D dengan hukum kendali:
%   e    = p - p_ref
%   pdot = -L * e
%
% Perbandingan utama:
%   - Kiri  (Weak Formation Control)  : Tanpa Leader absolut; bentuk persegi
%     tercapai, tetapi lokasi formasi bergeser dari target koordinat global.
%   - Kanan (Strong Formation Control): Drone 1 menjadi Leader (L(1,:) = [1 0 0 0]);
%     bentuk dan posisi global formasi terkunci presisi pada koordinat target.

clear; clc; close all;

% Tambahkan folder functions/ ke MATLAB path secara otomatis
scriptDir = fileparts(mfilename('fullpath'));
rootDir   = fileparts(scriptDir);
addpath(fullfile(rootDir, 'functions'));

% Posisi awal 4 drone (meter)
x0 = [2; 1; 10; 9];
y0 = [2; 10; 9; 3];

% Koordinat target formasi persegi 2m x 2m (meter)
x_ref = [8; 8; 10; 10];
y_ref = [5; 7;  7;  5];

tspan = [0 25];

%% 1. Weak Formation Control (Undirected Ring Graph, Tanpa Leader)
D_weak = diag([2 2 2 2]);
A_weak = [
    0 1 0 1;
    1 0 1 0;
    0 1 0 1;
    1 0 1 0
];
L_weak = D_weak - A_weak;

[tw, xw] = ode45(@(t, x) formation_dynamics(t, x, L_weak, x_ref), tspan, x0);
[~,  yw] = ode45(@(t, y) formation_dynamics(t, y, L_weak, y_ref), tw, y0);

%% 2. Strong Formation Control (Directed Spanning Tree + Drone 1 sebagai Leader)
D_strong = diag([0 1 1 1]);
A_strong = [
    0 0 0 0;
    0 0 1 0;
    0 0 0 1;
    1 0 0 0
];
L_strong = D_strong - A_strong;
L_strong(1, :) = [1 0 0 0]; % Kunci Drone 1 ke posisi referensi absolut

[ts, xs] = ode45(@(t, x) formation_dynamics(t, x, L_strong, x_ref), tspan, x0);
[~,  ys] = ode45(@(t, y) formation_dynamics(t, y, L_strong, y_ref), ts, y0);

%% Visualisasi Perbandingan 1x2 Subplot
colors = [
    0.80 0.10 0.10;  % Drone 1 (Leader pada Strong) - Merah
    0.00 0.45 0.74;  % Drone 2 - Biru
    0.20 0.65 0.32;  % Drone 3 - Hijau
    0.49 0.18 0.56   % Drone 4 - Ungu
];
polyIdx = [1 2 3 4 1]; % Indeks tertutup untuk menggambar poligon persegi

fig = figure('Color', 'w', 'Position', [100, 100, 1220, 540], ...
             'Name', 'Weak vs Strong Formation Control 2D');
if exist('theme', 'file')
    theme(fig, 'light');
end

% --- Subplot 1: Weak Formation Control ---
subplot(1, 2, 1); hold on; grid on; box on; axis equal;
% Poligon target referensi
hRef = plot(x_ref(polyIdx), y_ref(polyIdx), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.6);
plot(x_ref, y_ref, '+k', 'MarkerSize', 9, 'LineWidth', 1.6);
% Lintasan tiap drone
for i = 1:4
    plot(xw(:, i), yw(:, i), '-', 'Color', colors(i, :), 'LineWidth', 1.8);
end
% Poligon formasi akhir aktual
hAct = plot(xw(end, polyIdx), yw(end, polyIdx), '-k', 'LineWidth', 2.0);
% Titik awal dan akhir
hStart = plot(x0, y0, 'ok', 'MarkerFaceColor', 'w', 'MarkerSize', 7, 'LineWidth', 1.4);
for i = 1:4
    plot(xw(end, i), yw(end, i), 's', 'Color', colors(i, :), ...
         'MarkerFaceColor', colors(i, :), 'MarkerSize', 8);
    text(xw(end, i) + 0.25, yw(end, i) + 0.25, sprintf('D%d', i), ...
         'FontSize', 9, 'FontWeight', 'bold', 'Color', colors(i, :));
end
xlim([0 11.5]); ylim([0 11.5]);
xlabel('Posisi X (m)', 'FontSize', 10);
ylabel('Posisi Y (m)', 'FontSize', 10);
title({'(a) Weak Formation Control (Undirected)', ...
       'Bentuk Persegi Benar, Lokasi Global Bergeser'}, ...
       'FontSize', 11, 'FontWeight', 'bold');
legend([hStart, hRef, hAct], {'Posisi Awal', 'Target Referensi', 'Formasi Akhir Aktual'}, ...
       'Location', 'southwest', 'FontSize', 8.5);

% --- Subplot 2: Strong Formation Control ---
subplot(1, 2, 2); hold on; grid on; box on; axis equal;
% Poligon target referensi
hRef2 = plot(x_ref(polyIdx), y_ref(polyIdx), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.6);
plot(x_ref, y_ref, '+k', 'MarkerSize', 9, 'LineWidth', 1.6);
% Lintasan tiap drone
hTraj = gobjects(4, 1);
for i = 1:4
    hTraj(i) = plot(xs(:, i), ys(:, i), '-', 'Color', colors(i, :), 'LineWidth', 1.8);
end
% Poligon formasi akhir aktual
plot(xs(end, polyIdx), ys(end, polyIdx), '-k', 'LineWidth', 2.0);
% Titik awal dan akhir
plot(x0, y0, 'ok', 'MarkerFaceColor', 'w', 'MarkerSize', 7, 'LineWidth', 1.4);
for i = 1:4
    if i == 1
        markerStyle = 'p'; markerSz = 12; % Bintang untuk Leader
        lbl = 'D1 (Leader)';
    else
        markerStyle = 's'; markerSz = 8;
        lbl = sprintf('D%d', i);
    end
    plot(xs(end, i), ys(end, i), markerStyle, 'Color', colors(i, :), ...
         'MarkerFaceColor', colors(i, :), 'MarkerSize', markerSz);
    if i == 1
        text(xs(end, i) - 1.7, ys(end, i) - 0.55, lbl, ...
             'FontSize', 9, 'FontWeight', 'bold', 'Color', colors(i, :));
    else
        text(xs(end, i) + 0.25, ys(end, i) + 0.25, lbl, ...
             'FontSize', 9, 'FontWeight', 'bold', 'Color', colors(i, :));
    end
end
xlim([0 11.5]); ylim([0 11.5]);
xlabel('Posisi X (m)', 'FontSize', 10);
ylabel('Posisi Y (m)', 'FontSize', 10);
title({'(b) Strong Formation Control (Leader-Follower)', ...
       'Bentuk & Koordinat Global Terkunci Presisi'}, ...
       'FontSize', 11, 'FontWeight', 'bold');
legend(hTraj, {'Drone 1 (Leader)', 'Drone 2', 'Drone 3', 'Drone 4'}, ...
       'Location', 'southwest', 'FontSize', 8.5);

sgtitle('Perbandingan Weak vs. Strong Formation Control pada 4-Drone Swarm', ...
        'FontSize', 13, 'FontWeight', 'bold');

%% Ekspor Gambar ke Folder assets/
assetsDir = fullfile(rootDir, 'assets');
if ~exist(assetsDir, 'dir')
    mkdir(assetsDir);
end
outPath = fullfile(assetsDir, 'weak_vs_strong_formation.png');
exportgraphics(fig, outPath, 'Resolution', 200);
fprintf('Simulasi selesai. Gambar disimpan di: %s\n', outPath);
