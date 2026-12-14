namespace Robots;

record User
{
    public string IP { get; }
    public string Username { get; } = "root";
    public string Password { get; } = "easybot";
    public string ProgramsDir { get; } = "/programs";

    User(Uri uri)
    {
        IP = uri.Host;

        if (uri.UserInfo.Length > 0)
        {
            int separator = uri.UserInfo.IndexOf(':');
            Username = Uri.UnescapeDataString(uri.UserInfo[..separator]);
            Password = Uri.UnescapeDataString(uri.UserInfo[(separator + 1)..]);
        }

        if (uri.AbsolutePath.Length > 1)
            ProgramsDir = Uri.UnescapeDataString(uri.AbsolutePath).TrimEnd('/');
    }

    public static User? Parse(string? address)
    {
        if (!Uri.TryCreate(address, UriKind.Absolute, out var uri) || uri.Host.Length == 0
            || uri.Query.Length != 0 || uri.Fragment.Length != 0)
        {
            return null;
        }

        if (uri.UserInfo.Length > 0 && uri.UserInfo.IndexOf(':') <= 0)
            return null;

        User user = new(uri);

        if (user.ProgramsDir.Length == 0 || user.Username.Any(char.IsControl) || user.Password.Any(char.IsControl) || user.ProgramsDir.Any(char.IsControl))
            return null;

        return user;
    }

    public override string ToString() => IP;

    public void Deconstruct(out string ip, out string username, out string password, out string programsDir)
    {
        ip = IP;
        username = Username;
        password = Password;
        programsDir = ProgramsDir;
    }
}
