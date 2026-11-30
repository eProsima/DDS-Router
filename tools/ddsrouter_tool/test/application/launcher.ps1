Param(
    [Parameter(Position=0, Mandatory=$true)]
    [ValidateScript({Test-Path $_ -PathType Leaf -IsValid })]
    [String]
    # python3 binary
    $python_path,

    [Parameter(Position=1, Mandatory=$true)]
    [ValidateScript({Test-Path $_ -PathType Leaf -IsValid })]
    [String]
    # python script that keeps the  testing
    $test_script,

    [Parameter(Position=2, Mandatory=$true)]
    [ValidateScript({Test-Path $_ -PathType Leaf -IsValid })]
    [String]
    # ddsrouter creation binary full qualified path
    $tool_path,

    [Parameter(Position=3, Mandatory=$true)]
    [ValidateNotNullOrEmpty()]
    [String]
    # test_config_file
    $test_config_file
)

# The test runs in a new hidden console: the CTRL_C_EVENT it sends to the DDS Router reaches every
# process attached to the console, so it must not share the console with CTest.
#
# The console is created by Python's subprocess (CreateProcess) instead of Start-Process: Start-Process
# fails with "An attempt was made to reference a token that does not exist" when there is no
# interactive user session, e.g. on CI runners running as a service.
$new_console_launcher = `
    'import subprocess, sys; ' + `
    'startupinfo = subprocess.STARTUPINFO(); ' + `
    'startupinfo.dwFlags |= subprocess.STARTF_USESHOWWINDOW; ' + `
    'startupinfo.wShowWindow = 0; ' + `
    'sys.exit(subprocess.call(sys.argv[1:], ' + `
    'creationflags=subprocess.CREATE_NEW_CONSOLE, startupinfo=startupinfo))'

& $python_path -c $new_console_launcher `
    $python_path $test_script `
    --exe $tool_path `
    --config-file $test_config_file `
    --debug `
    --signal sigint
$exit_code = $LASTEXITCODE

if( $exit_code -ne 0 )
{
    $error_message = "Test: $test_config_file failed with exit code $exit_code."
    throw $error_message
}


