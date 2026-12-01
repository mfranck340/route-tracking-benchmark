function T2 = trim_warmup(T, warmupSec)
    if warmupSec <= 0
        T2 = T; return;
    end
    t0 = T.t_sim(1);
    keep = (T.t_sim - t0) >= warmupSec;
    T2 = T(keep, :);
end
