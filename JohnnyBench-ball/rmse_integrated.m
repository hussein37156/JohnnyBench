t = out.dq_true.Time;

raw = resample(out.dq_raw,t);
est = resample(out.dq_est,t);

v_true = squeeze(out.dq_true.Data);
v_raw = squeeze(raw.Data);
v_est = squeeze(est.Data);

if size(v_true,1) ~= numel(t)
    v_true = v_true.';
end
if size(v_raw,1) ~= numel(t)
    v_raw = v_raw.';
end
if size(v_est,1) ~= numel(t)
    v_est = v_est.';
end

RMSE_raw = sqrt(mean((v_raw-v_true).^2,1));
RMSE_KF = sqrt(mean((v_est-v_true).^2,1));

table((1:7)',RMSE_raw',RMSE_KF', ...
    'VariableNames',{'Joint','Raw_RMSE','KF_RMSE'})