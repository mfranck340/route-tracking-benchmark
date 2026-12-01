function M = compute_metrics(T, seg, dt)
    M = struct();

    % Helpers
    rmse = @(x) sqrt(mean(x.^2, "omitnan"));
    p95  = @(x) prctile(abs(x), 95);

    % Señales base
    cte  = getcol(T, "cte");
    he   = getcol(T, "heading_error");
    ve   = getcol(T, "v_error");

    M.cte_rmse = rmse(cte);
    M.cte_p95  = p95(cte);

    M.head_p95 = p95(he);

    M.v_rmse   = rmse(ve);
    M.v_p95    = p95(ve);

    % Confort: jerk y yaw-acc (filtra antes)
    jerk = getcol(T, "longitudinal_jerk");
    ax = getcol(T, "ax_body");
    if ~all(isnan(jerk))
        M.jerk_p95 = p95(jerk);
    elseif ~all(isnan(ax))
        ax_f = movmean(ax, 5, "omitnan");
        jerk = [NaN; diff(ax_f)/dt];
        M.jerk_p95 = p95(jerk);
    else
        M.jerk_p95 = NaN;
    end

    r = getcol(T, "yaw_rate");
    if ~all(isnan(r))
        r_f = movmean(r, 5, "omitnan");
        yaw_acc = [NaN; diff(r_f)/dt];
        M.yaw_acc_p95 = p95(yaw_acc);
    else
        M.yaw_acc_p95 = NaN;
    end

    % Compute-time
    cm = getcol(T, "compute_ms");
    if ~all(isnan(cm))
        M.compute_p95_ms = prctile(cm, 95);
        M.compute_mean_ms = mean(cm, "omitnan");
    else
        M.compute_p95_ms = NaN;
        M.compute_mean_ms = NaN;
    end

    % Saturaciones (si existen)
    M.sat_steer_pct = mean(getcol(T,"sat_steer")==1, "omitnan")*100;
    M.sat_thr_pct   = mean(getcol(T,"sat_throttle")==1, "omitnan")*100;
    M.sat_brk_pct   = mean(getcol(T,"sat_brake")==1, "omitnan")*100;

    % Status (si existe) → infeasible/err rate
    if ismember("status", T.Properties.VariableNames)
        st = string(T.status);
        M.err_pct = mean(st=="ERR", "omitnan")*100;
        M.kick_pct = mean(st=="KICK", "omitnan")*100;
    else
        M.err_pct = NaN; M.kick_pct = NaN;
    end

    % Segmentación: métricas por recta/curva
    M.cte_rmse_straight = rmse(cte(seg.isStraight));
    M.cte_rmse_curve    = rmse(cte(seg.isCurve));
    M.cte_p95_straight  = p95(cte(seg.isStraight));
    M.cte_p95_curve     = p95(cte(seg.isCurve));

    M.v_rmse_straight   = rmse(ve(seg.isStraight));
    M.v_rmse_curve      = rmse(ve(seg.isCurve));

    % Duración útil
    M.duration_s = T.t_sim(end) - T.t_sim(1);
end


function x = getcol(T, name)
    if ismember(name, T.Properties.VariableNames)
        x = T.(name);
    else
        x = NaN(height(T),1);
    end
end
