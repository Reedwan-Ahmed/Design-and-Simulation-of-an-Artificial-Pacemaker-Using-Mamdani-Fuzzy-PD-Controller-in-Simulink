function y = pacemaker_eval_fis(u)
% Auto-generated helper for Simulink fallback path
persistent fisObj
if isempty(fisObj)
    try
        fisObj = evalin('base', 'FPD_fis');
    catch
        try
            fisObj = evalin('base', 'FPD_Controller');
        catch
            fisObj = readfis('FPD_Controller.fis');
        end
    end
end
u = double(u(:)');
u = max(min(u,1),-1); % clamp to discourse [-1,1]
try
    y = evalfis(fisObj, u);
catch
    y = evalfis(u, fisObj);
end
if isempty(y)
    y = 0;
end
if numel(y) > 1
    y = y(1);
end
y = double(y);
end
