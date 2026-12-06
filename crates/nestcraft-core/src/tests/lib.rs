use super::*;

#[test]
fn error_displays_message() {
    let err = NestCraftError::InvalidInput("empty mesh".to_owned());
    assert_eq!(err.to_string(), "invalid NestCraft input: empty mesh");
}
