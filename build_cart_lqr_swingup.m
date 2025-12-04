function build_cart_lqr_swingup()
    % Make sure parameters & K are in workspace
    cart_lqr_setup;

    model = 'cart_lqr_swingup';

    % Close if already open
    if bdIsLoaded(model)
        close_system(model,0);
    end

    % Create new system
    new_system(model);
    open_system(model);

    % Set stop time
    set_param(model,'StopTime','10');

    % === 1. Plant: State-Space block (linear model) ===
    plantPath = [model '/Plant'];
    add_block('simulink/Continuous/State-Space', plantPath, ...
        'A','A', 'B','B', 'C','C', 'D','D', ...
        'X0','[0; 0; 10*pi/180; 0]', ...  % small initial tilt
        'Position',[200 120 300 180]);

    % === 2. LQR Gain block ===
    lqrPath = [model '/LQR'];
    add_block('simulink/Math Operations/Gain', lqrPath, ...
        'Gain','-K', ...
        'Multiplication','Matrix(K*u)', ...
        'Position',[340 120 390 150]);

    % === 3. Sine Wave: free-swing input (cart excitation) ===
    sinePath = [model '/SineInput'];
    add_block('simulink/Sources/Sine Wave', sinePath, ...
        'Amplitude','5', ...      % try 5 N, tune as needed
        'Frequency','1', ...      % rad/s
        'Phase','0', ...
        'Bias','0', ...
        'Position',[200 220 260 250]);

    % === 4. Step: switch to LQR at t_switch ===
    stepPath = [model '/SwitchStep'];
    add_block('simulink/Sources/Step', stepPath, ...
        'Time','2', ...           % control turns on at t = 2 s
        'Before','0', ...
        'After','1', ...
        'Position',[200 280 260 310]);

    % === 5. Switch: choose between SineInput and LQR ===
    switchPath = [model '/InputSwitch'];
    add_block('simulink/Signal Routing/Switch', switchPath, ...
        'Threshold','0.5', ...
        'Position',[420 150 470 210]);

    % === 6. Scope to see states ===
    scopePath = [model '/Scope'];
    add_block('simulink/Sinks/Scope', scopePath, ...
        'Position',[520 120 550 150]);

    % === 7. To Workspace to log states for animation ===
    toWsPath = [model '/ToWorkspace'];
    add_block('simulink/Sinks/To Workspace', toWsPath, ...
        'VariableName','states', ...
        'SaveFormat','Array', ...
        'Position',[520 170 600 200]);

    % === 8. Wire it up ===

    % Plant state output -> LQR input
    add_line(model, 'Plant/1', 'LQR/1');

    % LQR output -> Switch input 1 (controlled phase)
    add_line(model, 'LQR/1', 'InputSwitch/1');

    % Sine Wave -> Switch input 3 (free-swing phase)
    add_line(model, 'SineInput/1', 'InputSwitch/3');

    % Step -> Switch control input
    add_line(model, 'SwitchStep/1', 'InputSwitch/2');

    % Switch output -> Plant input (u)
    add_line(model, 'InputSwitch/1', 'Plant/1');

    % Plant output -> Scope
    add_line(model, 'Plant/1', 'Scope/1');

    % Plant output -> To Workspace
    add_line(model, 'Plant/1', 'ToWorkspace/1');

    % Neaten diagram a bit
    set_param(model,'SimulationCommand','update');

    % Save the model as .slx
    save_system(model);
    fprintf('Model "%s.slx" created and saved in current folder.\n', model);
end
