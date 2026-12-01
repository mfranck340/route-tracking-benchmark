function plot_run_overview(T, seg, figPrefix)
    t = T.t_sim;

    % 1) Trayectoria
    if all(ismember(["x","y","x_ref","y_ref"], T.Properties.VariableNames))
        figure;
        plot(T.x, T.y); hold on;
        plot(T.x_ref, T.y_ref);
        axis equal; grid on;
        legend("Actual","Reference","Location","best");
        xlabel("x [m]"); ylabel("y [m]");
        title("Trajectory");
        saveas(gcf, figPrefix + "_traj.png");
    end

    % 2) Errores vs tiempo
    figure;
    tiledlayout(3,1);

    nexttile;
    if ismember("cte", T.Properties.VariableNames)
        plot(t, T.cte); grid on;
        ylabel("CTE [m]"); title("CTE vs time");
    end

    nexttile;
    if ismember("heading_error", T.Properties.VariableNames)
        plot(t, T.heading_error); grid on;
        ylabel("Heading err [rad]"); title("Heading error vs time");
    end

    nexttile;
    if ismember("v_error", T.Properties.VariableNames)
        plot(t, T.v_error); grid on;
        ylabel("v error [m/s]"); xlabel("t [s]");
        title("Speed error vs time");
    end

    saveas(gcf, figPrefix + "_errors.png");

    % 3) Compute time
    if ismember("compute_ms", T.Properties.VariableNames)
        figure;
        plot(t, T.compute_ms); grid on;
        xlabel("t [s]"); ylabel("compute [ms]");
        title("Compute time per step");
        saveas(gcf, figPrefix + "_compute.png");
    end

    % 4) Segmentación (visual rápida)
    if ismember("kappa_ref", T.Properties.VariableNames)
        figure;
        plot(t, abs(T.kappa_ref)); hold on; grid on;
        yline(seg.kappa_th, "--");
        xlabel("t [s]"); ylabel("|kappa| [1/m]");
        title("Curvature magnitude + threshold");
        saveas(gcf, figPrefix + "_kappa.png");
    end
end
