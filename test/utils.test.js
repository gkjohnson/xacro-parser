import { normalizeExpression, tokenize } from '../src/utils.js';

describe( 'tokenize', () => {

	it( 'keeps quoted text together and separates adjacent operators', () => {

		expect( tokenize( `'hello world' + "a--b"*` + '`two  spaces`' ) ).toEqual( [
			"'hello world'", '+', '"a--b"', '*', '`two  spaces`',
		] );

	} );

	it( 'keeps escaped quotes and whitespace inside a token', () => {

		expect( tokenize( "'it\\'s a--b' + name" ) ).toEqual( [ "'it\\'s a--b'", '+', 'name' ] );

	} );

} );

describe( 'normalizeExpression', () => {

	it( 'normalizes every sign run according to the number of minus signs', () => {

		expect( normalizeExpression( '1--2--3' ) ).toBe( '1+2+3' );
		expect( normalizeExpression( '1--2+-3---4' ) ).toBe( '1+2-3-4' );

	} );

	it( 'leaves signs inside quoted text alone', () => {

		expect( normalizeExpression( `'left--arm' + "foo++bar" + 1--2` ) ).toBe( `'left--arm' + "foo++bar" + 1+2` );
		expect( normalizeExpression( "'it\\'s a--b' + `c++d`+-3" ) ).toBe( "'it\\'s a--b' + `c++d`-3" );

	} );

} );
