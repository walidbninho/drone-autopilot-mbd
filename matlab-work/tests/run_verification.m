%% run_verification.m — Automated V&V Flight-Envelope & Guidance Test Suite
% Projet : Drone Autopilot MBD
% Description : Vérifie quantitativement les 4 modes de mission sous turbulence
%               Dryden (MIL-F-8785C, W20 = 5 m/s) sans aucune mutation des .slx.

function report = run_verification()
    fprintf('================================================================\n');
    fprintf('   SUITE V&V AUTOMATISÉE — DRONE AUTOPILOT MBD                  \n');
    fprintf('================================================================\n');

    testDir    = fileparts(mfilename('fullpath'));
    matlabRoot = fileparts(testDir);
    prjFile    = fullfile(matlabRoot, 'DroneAutopilot_MBD.prj');

    curProj = matlab.project.rootProject;
    if isempty(curProj) || ~strcmpi(char(curProj.RootFolder), matlabRoot)
        openProject(prjFile);
    end

    top = 'DroneAutopilot_toplevel';
    load_system(top);

    dd = Simulink.data.dictionary.open('DroneParams.sldd');
    wp = getValue(getEntry(getSection(dd, 'Design Data'), 'mission_waypoints'));
    close(dd);

    durs = [10, 35, 35, 38];
    checks = struct('name', {}, 'value', {}, 'limit', {}, 'passed', {});
    idxC = 0;

    for mVal = 0:3
        simIn = Simulink.SimulationInput(top);
        simIn = simIn.setModelParameter('StopTime', num2str(durs(mVal+1)));
        simIn = simIn.setBlockParameter([top '/UAV Animation'], 'Commented', 'on');
        simIn = simIn.setVariable('use_sensor_fusion', 0, 'Workspace', 'global-workspace');
        simIn = simIn.setVariable('mission_mode', mVal, 'Workspace', 'global-workspace');
        out = sim(simIn);

        vs   = out.logsout.getElement('VehicleState').Values;
        msig = out.logsout.getElement('mode_output').Values;
        t    = vs.position.Time;
        pos  = squeeze(vs.position.Data); if size(pos,1)==3 && size(pos,2)~=3, pos=pos'; end
        att  = squeeze(vs.attitude.Data); if size(att,1)==3 && size(att,2)~=3, att=att'; end
        p3   = [pos(:,1), pos(:,2), -pos(:,3)];
        m_i  = interp1(msig.Time, double(squeeze(msig.Data)), t, 'previous', 'extrap');
        navIdx = find(m_i == 3);
        if isempty(navIdx), navIdx = (1:numel(t))'; end

        maxRoll  = max(abs(att(:,1))) * 180/pi;
        maxPitch = max(abs(att(:,2))) * 180/pi;

        if mVal == 0
            altErr = abs(p3(end,3) - 5.0);
            idxC = idxC + 1;
            checks(idxC) = mk_check('Mode 0 — Hover Altitude Error (m)', altErr, 0.50, altErr < 0.50);
            idxC = idxC + 1;
            checks(idxC) = mk_check('Mode 0 — Hover Max Attitude (deg)', max(maxRoll, maxPitch), 5.0, max(maxRoll, maxPitch) < 5.0);
        elseif mVal == 1
            errWp = norm(p3(end,:) - wp(end,:));
            idxC = idxC + 1;
            checks(idxC) = mk_check('Mode 1 — 3D Waypoint Final Error (m)', errWp, 0.25, errWp < 0.25);
            idxC = idxC + 1;
            checks(idxC) = mk_check('Mode 1 — Flight Envelope |Roll,Pitch| (deg)', max(maxRoll, maxPitch), 35.0, max(maxRoll, maxPitch) < 35.0);
        elseif mVal == 2
            ct = zeros(numel(navIdx), 1);
            for k = 1:numel(navIdx)
                dmin = inf; pk = p3(navIdx(k), :);
                for s = 1:(size(wp,1)-1)
                    a = wp(s,:); b = wp(s+1,:); ab = b - a;
                    u = max(min(dot(pk-a, ab) / dot(ab,ab), 1), 0);
                    dmin = min(dmin, norm(pk - (a + u*ab)));
                end
                ct(k) = dmin;
            end
            rmseCt = sqrt(mean(ct.^2));
            errEnd = norm(p3(end,:) - wp(end,:));
            idxC = idxC + 1;
            checks(idxC) = mk_check('Mode 2 — 3D LOS Cross-Track RMSE (m)', rmseCt, 0.35, rmseCt < 0.35);
            idxC = idxC + 1;
            checks(idxC) = mk_check('Mode 2 — 3D LOS Final Error (m)', errEnd, 0.25, errEnd < 0.25);
            idxC = idxC + 1;
            checks(idxC) = mk_check('Mode 2 — Flight Envelope |Roll,Pitch| (deg)', max(maxRoll, maxPitch), 35.0, max(maxRoll, maxPitch) < 35.0);
        else
            t0 = t(navIdx(1)); tau = t(navIdx) - t0;
            w = 2*pi/28.0; Ax=10.0; Ay=8.0; Az=2.0; z0=5.0;
            pref = [Ax*sin(w*tau), 0.5*Ay*sin(2*w*tau), z0 + Az*(1 - cos(w*tau))];
            rmseF8 = sqrt(mean(vecnorm(p3(navIdx,:) - pref, 2, 2).^2));
            idxC = idxC + 1;
            checks(idxC) = mk_check('Mode 3 — 3D Figure-8 Tracking RMSE (m)', rmseF8, 0.50, rmseF8 < 0.50);
            idxC = idxC + 1;
            checks(idxC) = mk_check('Mode 3 — Flight Envelope |Roll,Pitch| (deg)', max(maxRoll, maxPitch), 35.0, max(maxRoll, maxPitch) < 35.0);
        end
    end

    % Vérification intégrité MBD (modèle non sali)
    isClean = strcmp(get_param(top, 'Dirty'), 'off');
    idxC = idxC + 1;
    checks(idxC) = mk_check('MBD Integrity — Model Dirty Flag (0=clean)', double(~isClean), 0.5, isClean);

    %% Affichage du rapport V&V
    fprintf('\n%-46s | %8s | %8s | %s\n', 'Requirement Check', 'Measured', 'Limit', 'Result');
    fprintf('%s\n', repmat('-', 1, 78));
    nPass = 0;
    for i = 1:numel(checks)
        st = 'FAIL';
        if checks(i).passed, st = 'PASS'; nPass = nPass + 1; end
        fprintf('%-46s | %8.3f | <%7.2f | %s\n', checks(i).name, checks(i).value, checks(i).limit, st);
    end
    fprintf('%s\n', repmat('-', 1, 78));
    fprintf('TOTAL V&V : %d / %d PASS\n', nPass, numel(checks));

    report.checks = checks;
    report.nPass  = nPass;
    report.nTotal = numel(checks);

    if nPass ~= numel(checks)
        error('V&V SUITE FAILED: %d/%d assertions failed.', numel(checks)-nPass, numel(checks));
    end
end

function c = mk_check(name, val, lim, ok)
    c.name   = name;
    c.value  = val;
    c.limit  = lim;
    c.passed = ok;
end
