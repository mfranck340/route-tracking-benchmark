function seg = segment_by_curvature(T, kappa_th)
    seg = struct();
    if ~ismember("kappa_ref", T.Properties.VariableNames)
        seg.isCurve = false(height(T),1);
        seg.isStraight = true(height(T),1);
        seg.kappa_th = kappa_th;
        return;
    end

    kappa = T.kappa_ref;
    % Suavizado ligero opcional
    kappa_s = movmean(kappa, 5, "omitnan");

    seg.isCurve = abs(kappa_s) >= kappa_th;
    seg.isStraight = ~seg.isCurve;
    seg.kappa_th = kappa_th;
end
