function tracking_stop_sfunc(block)
% Stop the simulation normally so Simulink keeps data through the last step.
block.NumDialogPrms = 0;
block.NumInputPorts = 0;
block.NumOutputPorts = 1;
block.OutputPort(1).Dimensions = 1;
block.OutputPort(1).SamplingMode = "Sample";
block.SampleTimes = [0.02 0];
block.SimStateCompliance = "DefaultSimState";
block.RegBlockMethod("Outputs",@outputs);
end

function outputs(block)
runDir = get_param(block.BlockHandle,"UserData");
block.OutputPort(1).Data = double(isfile(fullfile(runDir,"tracking_stop.flag")));
end
