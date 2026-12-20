function pathA_build_conditioning(asmModel)
% PATHA_BUILD_CONDITIONING  Build the Path A signal-conditioning subsystem HIL_Conditioning.
%
%   pathA_build_conditioning            builds HIL_Conditioning_test.slx (standalone, for the self-test)
%   pathA_build_conditioning(asmModel)  also copies the ASM model to <name>_PathA.slx and adds
%                                       HIL_Conditioning and the HIL_Monitor inports to the COPY.
%
% The ORIGINAL model is never changed. Conversions (same as pathA_conditioning_reference.py):
%   APP1_V = 0.5 + 0.04*Pos_AccPedal[%]   (0..100 %  -> 0.5..4.5 V)
%   APP2_V = APP1_V/2
%   BRK_SW = relay: on above 5 % brake pedal, off below 3 %
%   GEAR_D = (round(SelectorLever) ==  1),  GEAR_R = (round(SelectorLever) == -1)
%   BRK_PRESS_V = 0.5 + 0.04*p_FL_Brake[bar]  (0..100 bar -> 0.5..4.5 V)
% All voltages are clipped to 0..5 V.
%
% After building into the copy: connect the four inputs of HIL_Conditioning to the Driver and
% VehicleDynamics signals of the same names, expose its six outputs to ConfigurationDesk as the
% model port block "HIL_Conditioning" (the name the mapper expects), re-import the model topology in a
% ConfigurationDesk project copy, then run dspace_cfd_mapper.py.  This script has not been run on
% the project PC: check it on MATLAB R2026a first (pathA_conditioning_selftest).

    here = fileparts(mfilename('fullpath'));
    % ---------- standalone test model ----------
    tm = 'HIL_Conditioning_test';
    if bdIsLoaded(tm), close_system(tm, 0); end
    new_system(tm); open_system(tm);
    set_param(tm, 'Solver', 'FixedStepDiscrete', 'FixedStep', '0.001', 'StopTime', '14');
    inNames  = {'Pos_AccPedal', 'Pos_BrakePedal', 'SelectorLever', 'p_FL_Brake'};
    outNames = {'APP1_V', 'APP2_V', 'BRK_SW', 'GEAR_D', 'GEAR_R', 'BRK_PRESS_V'};
    sub = [tm '/HIL_Conditioning'];
    add_conditioning(sub, [300 80 520 380]);
    for k = 1:4
        p = [tm '/' inNames{k}];
        add_block('simulink/Sources/In1', p, 'Position', [100 80+k*60 130 94+k*60], 'Interpolate', 'off');
        add_line(tm, [inNames{k} '/1'], ['HIL_Conditioning/' num2str(k)], 'autorouting', 'on');
    end
    for k = 1:6
        p = [tm '/' outNames{k}];
        add_block('simulink/Sinks/Out1', p, 'Position', [650 60+k*45 680 74+k*45]);
        add_line(tm, ['HIL_Conditioning/' num2str(k)], [outNames{k} '/1'], 'autorouting', 'on');
    end
    save_system(tm, fullfile(here, [tm '.slx']));
    fprintf('Built %s\n', fullfile(here, [tm '.slx']));

    % ---------- optional: copy of the ASM model ----------
    if nargin < 1 || isempty(asmModel), return; end
    [d, n, e] = fileparts(asmModel);
    if isempty(e), e = '.slx'; end
    src = fullfile(d, [n e]);
    dst = fullfile(d, [n '_PathA' e]);
    if strcmpi(src, dst), error('Refusing to overwrite the original model.'); end
    copyfile(src, dst);
    m = [n '_PathA'];
    load_system(dst);
    if ~isempty(find_system(m, 'SearchDepth', 1, 'Name', 'HIL_Conditioning'))
        error('%s already contains HIL_Conditioning.', m);
    end
    add_conditioning([m '/HIL_Conditioning'], [50 1600 270 1900]);
    % monitor inports for the VCU actuator outputs (monitor only: terminated, never fed to the plant)
    mon = {'BRK_ACT_PWM', 'STEER_ACT_PWM', 'STEER_DIR'};
    for k = 1:3
        add_block('simulink/Sources/In1', [m '/' mon{k}], 'Position', [50 1950+k*50 80 1964+k*50]);
        add_block('simulink/Sinks/Terminator', [m '/' mon{k} '_term'], 'Position', [150 1950+k*50 170 1964+k*50]);
        add_line(m, [mon{k} '/1'], [mon{k} '_term/1']);
    end
    save_system(m);
    fprintf(['Added HIL_Conditioning and monitor inports to %s.\n' ...
             'Next: connect its inputs to Pos_AccPedal, Pos_BrakePedal, SelectorLever, p_FL_Brake.\n'], dst);
end

function add_conditioning(sub, pos)
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', pos);
    delete_line(sub, 'In1/1', 'Out1/1');
    delete_block([sub '/In1']); delete_block([sub '/Out1']);
    ins  = {'Pos_AccPedal', 'Pos_BrakePedal', 'SelectorLever', 'p_FL_Brake'};
    outs = {'APP1_V', 'APP2_V', 'BRK_SW', 'GEAR_D', 'GEAR_R', 'BRK_PRESS_V'};
    for k = 1:4
        add_block('simulink/Sources/In1', [sub '/' ins{k}], 'Position', [30 40+k*90 60 54+k*90]);
    end
    for k = 1:6
        add_block('simulink/Sinks/Out1', [sub '/' outs{k}], 'Position', [760 40+k*70 790 54+k*70]);
    end
    % APP1 / APP2
    lin_volt(sub, 'APP1', 'Pos_AccPedal', 'APP1_V', 130);
    add_block('simulink/Math Operations/Gain', [sub '/APP2_half'], 'Gain', '0.5', 'Position', [640 190 680 220]);
    add_line(sub, 'APP1_clip/1', 'APP2_half/1');
    add_line(sub, 'APP2_half/1', 'APP2_V/1');
    % brake switch with hysteresis
    add_block('simulink/Discontinuities/Relay', [sub '/BRK_relay'], 'OnSwitchValue', '5', 'OffSwitchValue', '3', ...
              'OnOutputValue', '1', 'OffOutputValue', '0', 'Position', [300 260 340 290]);
    add_line(sub, 'Pos_BrakePedal/1', 'BRK_relay/1');
    add_line(sub, 'BRK_relay/1', 'BRK_SW/1');
    % gear D / R
    add_block('simulink/Math Operations/Rounding Function', [sub '/SEL_round'], 'Operator', 'round', 'Position', [150 400 190 430]);
    add_line(sub, 'SelectorLever/1', 'SEL_round/1');
    cmp(sub, 'GEAR_D', '1', 380);
    cmp(sub, 'GEAR_R', '-1', 450);
    % brake pressure
    lin_volt(sub, 'BRKP', 'p_FL_Brake', 'BRK_PRESS_V', 530);
end

function lin_volt(sub, tag, in, out, y)
    add_block('simulink/Discontinuities/Saturation', [sub '/' tag '_lim'], 'UpperLimit', '100', 'LowerLimit', '0', 'Position', [150 y 190 y+30]);
    add_block('simulink/Math Operations/Gain', [sub '/' tag '_gain'], 'Gain', '0.04', 'Position', [250 y 290 y+30]);
    add_block('simulink/Math Operations/Bias', [sub '/' tag '_bias'], 'Bias', '0.5', 'Position', [350 y 390 y+30]);
    add_block('simulink/Discontinuities/Saturation', [sub '/' tag '_clip'], 'UpperLimit', '5', 'LowerLimit', '0', 'Position', [450 y 490 y+30]);
    add_line(sub, [in '/1'], [tag '_lim/1']);
    add_line(sub, [tag '_lim/1'], [tag '_gain/1']);
    add_line(sub, [tag '_gain/1'], [tag '_bias/1']);
    add_line(sub, [tag '_bias/1'], [tag '_clip/1']);
    add_line(sub, [tag '_clip/1'], [out '/1']);
end

function cmp(sub, out, val, y)
    add_block('simulink/Logic and Bit Operations/Compare To Constant', [sub '/' out '_cmp'], 'relop', '==', ...
              'const', val, 'Position', [300 y 350 y+30]);
    add_block('simulink/Signal Attributes/Data Type Conversion', [sub '/' out '_dbl'], 'OutDataTypeStr', 'double', ...
              'Position', [420 y 460 y+30]);
    add_line(sub, 'SEL_round/1', [out '_cmp/1']);
    add_line(sub, [out '_cmp/1'], [out '_dbl/1']);
    add_line(sub, [out '_dbl/1'], [out '/1']);
end
