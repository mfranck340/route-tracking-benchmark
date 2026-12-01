function [T, meta] = load_run(csvPath)
    T = readtable(csvPath);

    meta = struct();
    metaPath = replace(csvPath, ".csv", "_meta.json");
    if exist(metaPath, "file")
        txt = fileread(metaPath);
        meta = jsondecode(txt);
    end
end
