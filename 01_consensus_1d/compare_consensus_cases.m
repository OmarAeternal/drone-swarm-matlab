%% Perbandingan 3 Kasus Consensus 1D pada Drone Swarm (6 Quadcopter)
% Studi Kasus: Sinkronisasi ketinggian terbang (altitude consensus) pada
% 6 drone otonom tanpa pengendali pusat menggunakan hukum kendali:
%   xdot = -L * x
%
% Skrip ini membandingkan tiga topologi komunikasi utama:
%   1. Disconnected Graph       -> Gagal mencapai konsensus global (terpecah 2 klaster)
%   2. Connected Undirected     -> Mencapai konsensus di nilai rata-rata awal (3.5 m)
%   3. Directed Leader-Follower -> Seluruh drone mengikuti ketinggian Leader (Drone 5 = 5.0 m)

clear; clc; close all;

% Tambahkan folder functions/ ke MATLAB path secara otomatis
scriptDir = fileparts(mfilename('fullpath'));
rootDir   = fileparts(scriptDir);
addpath(fullfile(rootDir, 'functions'));

% Ketinggian awal masing-masing drone (meter)
x0 = [1; 2; 3; 4; 5; 6];

%% 1. Kasus Disconnected Graph (Undirected, 2 Sub-kelompok Terpisah)
% Drone 1-4 saling terhubung, Drone 5-6 saling terhubung, tanpa jembatan komunikasi
D1 = diag([1 3 2 2 1 1]);
A1 = [
    0 1 0 0 0 0;
    1 0 1 1 0 0;
    0 1 0 1 0 0;
    0 1 1 0 0 0;
    0 0 0 0 0 1;
    0 0 0 0 1 0
];
L1 = D1 - A1;
[t1, x1] = ode45(@(t, x) consensus_dynamics(t, x, L1), [0 12], x0);

%% 2. Kasus Connected Undirected Graph (Terhubung Penuh)
% Jembatan komunikasi antara Drone 4 dan Drone 5 menyatukan seluruh swarm
D2 = diag([1 3 2 3 2 1]);
A2 = [
    0 1 0 0 0 0;
    1 0 1 1 0 0;
    0 1 0 1 0 0;
    0 1 1 0 1 0;
    0 0 0 1 0 1;
    0 0 0 0 1 0
];
L2 = D2 - A2;
[t2, x2] = ode45(@(t, x) consensus_dynamics(t, x, L2), [0 16], x0);

%% 3. Kasus Directed Leader-Follower (Spanning Tree Berakar di Drone 5)
% Baris ke-5 bernilai nol -> Drone 5 menjadi Leader (ketinggian tetap 5.0 m)
D3 = diag([1 1 1 2 0 1]);
A3 = [
    0 1 0 0 0 0;
    0 0 0 1 0 0;
    0 1 0 0 0 0;
    0 0 1 0 1 0;
    0 0 0 0 0 0;
    0 0 0 0 1 0
];
L3 = D3 - A3;
[t3, x3] = ode45(@(t, x) consensus_dynamics(t, x, L3), [0 30], x0);

%% Visualisasi Perbandingan 1x3 Subplot
colors = [
    0.00 0.45 0.74;  % Drone 1 - Biru
    0.85 0.33 0.10;  % Drone 2 - Oranye
    0.93 0.69 0.13;  % Drone 3 - Kuning Emas
    0.49 0.18 0.56;  % Drone 4 - Ungu
    0.80 0.10 0.10;  % Drone 5 - Merah (Leader pada Kasus 3)
    0.20 0.65 0.32   % Drone 6 - Hijau
];

fig = figure('Color', 'w', 'Position', [80, 120, 1420, 460], ...
             'Name', 'Perbandingan Consensus 1D Drone Swarm');
if exist('theme', 'file')
    theme(fig, 'light');
end

% --- Subplot 1: Disconnected Graph ---
subplot(1, 3, 1); hold on; grid on; box on;
for i = 1:6
    plot(t1, x1(:, i), 'LineWidth', 2.0, 'Color', colors(i, :));
end
yline(2.5, '--k', 'Klaster 1 (2.5 m)', 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5);
yline(5.5, '--k', 'Klaster 2 (5.5 m)', 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5);
title({'(a) Disconnected Graph', 'Terpecah Menjadi 2 Klaster'}, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Waktu (detik)', 'FontSize', 10);
ylabel('Ketinggian Drone, z (m)', 'FontSize', 10);
ylim([0.5 6.5]); xlim([0 12]);

% --- Subplot 2: Connected Undirected Graph ---
subplot(1, 3, 2); hold on; grid on; box on;
for i = 1:6
    plot(t2, x2(:, i), 'LineWidth', 2.0, 'Color', colors(i, :));
end
yline(mean(x0), '--k', 'Rata-rata = 3.5 m', 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5);
title({'(b) Connected Undirected Graph', 'Konvergen ke Rata-rata Awal'}, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Waktu (detik)', 'FontSize', 10);
ylabel('Ketinggian Drone, z (m)', 'FontSize', 10);
ylim([0.5 6.5]); xlim([0 16]);

% --- Subplot 3: Directed Leader-Follower ---
subplot(1, 3, 3); hold on; grid on; box on;
hLines = gobjects(6, 1);
for i = 1:6
    lw = 2.0;
    if i == 5
        lw = 2.8; % Sorot lintasan Leader
    end
    hLines(i) = plot(t3, x3(:, i), 'LineWidth', lw, 'Color', colors(i, :));
end
yline(x0(5), '--k', 'Target Leader = 5.0 m', 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5);
title({'(c) Directed Leader-Follower', 'Spanning Tree Berakar di Drone 5'}, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Waktu (detik)', 'FontSize', 10);
ylabel('Ketinggian Drone, z (m)', 'FontSize', 10);
ylim([0.5 6.5]); xlim([0 30]);

legend(hLines, {'Drone 1', 'Drone 2', 'Drone 3', 'Drone 4', 'Drone 5 (Leader)', 'Drone 6'}, ...
       'Location', 'southeast', 'FontSize', 8.5);

sgtitle('Sinkronisasi Ketinggian (Consensus 1D) pada 6-Drone Swarm', ...
        'FontSize', 13, 'FontWeight', 'bold');

%% Ekspor Gambar ke Folder assets/
assetsDir = fullfile(rootDir, 'assets');
if ~exist(assetsDir, 'dir')
    mkdir(assetsDir);
end
outPath = fullfile(assetsDir, 'consensus_1d_comparison.png');
exportgraphics(fig, outPath, 'Resolution', 200);
fprintf('Simulasi selesai. Gambar disimpan di: %s\n', outPath);
