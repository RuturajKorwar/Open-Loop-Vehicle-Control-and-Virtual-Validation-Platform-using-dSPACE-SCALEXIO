function ok = pathA_conditioning_selftest()
% PATHA_CONDITIONING_SELFTEST  Simulate HIL_Conditioning_test.slx with the reference test vectors
% (../config/conditioning_test_vectors.csv, written by pathA_conditioning_reference.py) and compare.
    here = fileparts(mfilename('fullpath'));
    mdl = fullfile(here, 'HIL_Conditioning_test.slx');
    if ~isfile(mdl), pathA_build_conditioning(); end
    T = readtable(fullfile(here, '..', 'config', 'conditioning_test_vectors.csv'));
    load_system(mdl);
    u = [T.t, T.Pos_AccPedal, T.Pos_BrakePedal, T.SelectorLever, T.p_FL_Brake];
    out = sim('HIL_Conditioning_test', 'LoadExternalInput', 'on', 'ExternalInput', mat2str(u), ...
              'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', 'TimeSaveName', 'tout');
    t = out.tout; y = out.yout;
    names = {'APP1_V', 'APP2_V', 'BRK_SW', 'GEAR_D', 'GEAR_R', 'BRK_PRESS_V'};
    bad = 0;
    for r = 1:height(T)
        [~, i] = min(abs(t - (T.t(r) + 0.5)));      % middle of each 1 s step
        for k = 1:6
            ref = T.(names{k})(r); tol = 0.02 * endsWith(names{k}, '_V');
            if abs(y(i, k) - ref) > tol
                bad = bad + 1;
                fprintf('t=%.1f %s: model %.3f, expected %.3f\n', T.t(r), names{k}, y(i, k), ref);
            end
        end
    end
    ok = (bad == 0);
    if ok, disp('HIL_Conditioning self-test PASS'); else, fprintf('HIL_Conditioning self-test: %d mismatches\n', bad); end
end
