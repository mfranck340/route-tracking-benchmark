clear; clc; close all;

logDir = "../dataset/exp_velocity";
outDir = "./out";
if ~exist(outDir, 'dir'); mkdir(outDir); end

% Lista de CSVs (uno por controlador/escenario)
csvFiles = [
    fullfile(logDir, "log_route16_MPC_STANDARD_3.5_10.0.csv")
    fullfile(logDir, "log_route16_MPC_ADAPTIVE_3.5_10.0.csv")
    fullfile(logDir, "log_route16_DeePC_3.5_10.0.csv")
    fullfile(logDir, "log_route16_LQR_3.5_10.0.csv")
];

% Parámetros globales
dt = 0.05;               % tu DT (si t_sim existe puedes ignorarlo)
warmupSec = 2.0;         % recorta 2 s de arranque (recomendado)
kappa_th = 0.005;         % umbral de curvatura (1/m). Ajusta con histograma.

allMetrics = [];

for i = 1:numel(csvFiles)
    csvPath = csvFiles(i);
    [T, meta] = load_run(csvPath);

    % Añade un t uniforme si no existe t_sim
    if ~ismember("t_sim", T.Properties.VariableNames)
        if ismember("tick", T.Properties.VariableNames)
            T.t_sim = T.tick * dt;
        else
            T.t_sim = (0:height(T)-1)' * dt;
        end
    end

    % Warm-up trimming
    T = trim_warmup(T, warmupSec);

    % Segmentación recta/curva
    seg = segment_by_curvature(T, kappa_th);

    % Métricas (global + por segmentos)
    M = compute_metrics(T, seg, dt);

    % Etiquetas desde metadata (o fallback por nombre de archivo)
    if isfield(meta, "controller_type")
        M.controller = string(meta.controller_type);
    else
        [~, base, ~] = fileparts(csvPath);
        M.controller = string(base);
    end
    if isfield(meta, "route_id"); M.route_id = meta.route_id; else; M.route_id = NaN; end
    if isfield(meta, "town"); M.town = string(meta.town); else; M.town = ""; end

    allMetrics = [allMetrics; struct2table(M)];

    % Figuras por run
    figPrefix = fullfile(outDir, M.controller);
    plot_run_overview(T, seg, figPrefix);
    plot_distributions(T, seg, figPrefix);
    close all;
end

% Guardar tabla resumen
summaryPath = fullfile(outDir, "summary_metrics.csv");
writetable(allMetrics, summaryPath);
disp(allMetrics);
fprintf("✅ Summary guardada en: %s\n", summaryPath);
