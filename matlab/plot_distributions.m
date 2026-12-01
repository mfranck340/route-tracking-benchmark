function plot_distributions(T, seg, figPrefix)
    dt = median(diff(T.t_sim), "omitnan");
    if isnan(dt) || dt <= 0; dt = 0.05; end

    % CTE distribution straight vs curve
    if ismember("cte", T.Properties.VariableNames)
        figure;
        cte = T.cte;
        groups = categorical([repmat("Straight", sum(seg.isStraight),1); repmat("Curve", sum(seg.isCurve),1)]);
        boxchart(groups, [cte(seg.isStraight); cte(seg.isCurve)]);
        grid on; ylabel("CTE [m]");
        title("CTE distribution by segment");
        saveas(gcf, figPrefix + "_cte_box.png");
    end

    % Jerk distribution (global)
    if ismember("longitudinal_jerk", T.Properties.VariableNames)
        jerk = T.longitudinal_jerk;
    elseif ismember("ax_body", T.Properties.VariableNames)
        ax = movmean(T.ax_body, 5, "omitnan");
        jerk = [NaN; diff(ax)/dt];
    else
        jerk = [];
    end
    if ~isempty(jerk)
        figure;
        histogram(jerk, 80);
        grid on; xlabel("jerk_x [m/s^3]"); ylabel("count");
        title("Jerk distribution");
        saveas(gcf, figPrefix + "_jerk_hist.png");
    end

    % Yaw acceleration distribution
    if ismember("yaw_rate", T.Properties.VariableNames)
        r = movmean(T.yaw_rate, 5, "omitnan");
        yaw_acc = [NaN; diff(r)/dt];

        figure;
        histogram(yaw_acc, 80);
        grid on; xlabel("yaw\_acc [rad/s^2]"); ylabel("count");
        title("Yaw acceleration distribution");
        saveas(gcf, figPrefix + "_yawacc_hist.png");
    end
end
